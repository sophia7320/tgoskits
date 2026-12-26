use crate::boot_cell::BootCell;

#[derive(Clone, Copy)]
struct BootEntropy {
    seed: [u8; 32],
    source: BootEntropySource,
}

#[derive(Clone, Copy)]
enum BootEntropySource {
    UefiRng,
    FdtRngSeed,
    BoardFallback,
}

static BOOT_ENTROPY: BootCell<Option<BootEntropy>> = BootCell::new(None);

pub(crate) fn capture(uefi_seed: Option<[u8; 32]>) {
    let entropy = select_boot_entropy(uefi_seed, crate::fdt::boot_entropy())
        .or_else(|| board_boot_entropy().map(|seed| (seed, BootEntropySource::BoardFallback)))
        .map(|(seed, source)| BootEntropy { seed, source });

    match entropy {
        Some(BootEntropy {
            source: BootEntropySource::UefiRng,
            ..
        }) => println!("Boot entropy source: UEFI RNG"),
        Some(BootEntropy {
            source: BootEntropySource::FdtRngSeed,
            ..
        }) => println!("Boot entropy source: FDT /chosen/rng-seed"),
        Some(BootEntropy {
            source: BootEntropySource::BoardFallback,
            ..
        }) => println!("Boot entropy source: ESP32-S31 eFuse MAC + boot timer fallback"),
        None => println!("No trusted boot entropy source is available"),
    }

    // SAFETY: prepare_primary runs once on the boot CPU before secondary
    // CPUs start, and this publication occurs before the MMU is enabled.
    unsafe { BOOT_ENTROPY.update(|captured| *captured = entropy) };
}

/// Returns the firmware-provided seed captured for this boot.
///
/// The seed is available when firmware supplied the UEFI RNG protocol, an
/// exact 32-byte FDT `/chosen/rng-seed` property, or the ESP32-S31 board
/// fallback (which mixes the factory eFuse MAC and boot timer when no
/// firmware seed exists). Callers must not substitute replayable timing or
/// address state when this returns `None`.
pub fn boot_entropy() -> Option<[u8; 32]> {
    BOOT_ENTROPY.as_ref().map(|entropy| entropy.seed)
}

fn select_boot_entropy(
    uefi: Option<[u8; 32]>,
    fdt: Option<[u8; 32]>,
) -> Option<([u8; 32], BootEntropySource)> {
    uefi.map(|seed| (seed, BootEntropySource::UefiRng))
        .or_else(|| fdt.map(|seed| (seed, BootEntropySource::FdtRngSeed)))
}

#[cfg(target_arch = "riscv32")]
fn board_boot_entropy() -> Option<[u8; 32]> {
    crate::arch::board_boot_entropy()
}

#[cfg(not(target_arch = "riscv32"))]
fn board_boot_entropy() -> Option<[u8; 32]> {
    None
}

/// Expands four board-derived words into one 32-byte boot seed.
#[cfg(any(target_arch = "riscv32", test))]
pub(crate) fn mix_boot_seed(words: [u64; 4]) -> [u8; 32] {
    let mut state = 0x6a09_e667_f3bc_c909u64;
    let mut seed = [0u8; 32];
    for (index, word) in words.into_iter().enumerate() {
        state = splitmix64(state ^ word ^ (index as u64).wrapping_mul(0x9e37_79b9_7f4a_7c15));
        state ^= splitmix64(word ^ (index as u64).wrapping_add(1)).rotate_left(17);
        seed[index * 8..(index + 1) * 8].copy_from_slice(&state.to_le_bytes());
    }
    seed
}

#[cfg(any(target_arch = "riscv32", test))]
fn splitmix64(mut value: u64) -> u64 {
    value = (value ^ (value >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    value = (value ^ (value >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
    value ^ (value >> 31)
}

#[cfg(test)]
mod tests {
    use super::{BootEntropySource, select_boot_entropy};

    #[test]
    fn uefi_rng_takes_precedence_over_fdt_rng_seed() {
        let uefi = [0x11; 32];
        let fdt = [0x22; 32];
        let (seed, source) =
            select_boot_entropy(Some(uefi), Some(fdt)).expect("select boot entropy");

        assert_eq!(seed, uefi);
        assert!(matches!(source, BootEntropySource::UefiRng));
    }

    #[test]
    fn fdt_rng_seed_is_used_without_uefi_rng() {
        let fdt = [0x22; 32];
        let (seed, source) = select_boot_entropy(None, Some(fdt)).expect("select boot entropy");

        assert_eq!(seed, fdt);
        assert!(matches!(source, BootEntropySource::FdtRngSeed));
    }

    #[test]
    fn missing_trusted_source_remains_explicit() {
        assert!(select_boot_entropy(None, None).is_none());
    }

    #[test]
    fn board_fallback_seed_tracks_mac_and_boot_time() {
        let a = super::mix_boot_seed([0x0102_0304_0506, 10, 20, 30]);
        let b = super::mix_boot_seed([0x0102_0304_0507, 10, 20, 30]);
        let c = super::mix_boot_seed([0x0102_0304_0506, 11, 20, 30]);
        assert_ne!(a, [0; 32]);
        assert_ne!(a, b);
        assert_ne!(a, c);
    }
}

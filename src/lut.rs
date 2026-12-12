//! Waveform tables sent to the LUT registers of UC81xx/UC82xx controllers.

/// A waveform table: the register command and its payload of `N` bytes.
pub(crate) struct Lut<const N: usize> {
    pub command: u8,
    pub payload: [u8; N],
}

/// Builds a table from its leading bytes; the rest of the payload is zero, as in the C++ tables.
pub(crate) const fn lut<const N: usize, const H: usize>(command: u8, head: [u8; H]) -> Lut<N> {
    let mut payload = [0; N];
    let mut i = 0;
    while i < H {
        payload[i] = head[i];
        i += 1;
    }
    Lut { command, payload }
}

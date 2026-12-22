//! Fixed capacity ASCII formatting, used instead of `core::fmt`.

/// Text that is silently truncated after `N` bytes.
#[derive(Clone, Copy, Debug)]
pub struct Line<const N: usize> {
    bytes: [u8; N],
    len: usize,
}

impl<const N: usize> Default for Line<N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const N: usize> Line<N> {
    pub const fn new() -> Self {
        Self {
            bytes: [0; N],
            len: 0,
        }
    }

    /// Appends the ASCII characters of `text`; others are skipped.
    pub fn push_str(&mut self, text: &str) -> &mut Self {
        for byte in text.bytes().filter(u8::is_ascii) {
            if self.len < N {
                self.bytes[self.len] = byte;
                self.len += 1;
            }
        }
        self
    }

    pub fn push_int(&mut self, value: i32) -> &mut Self {
        self.push_int_padded(value, 0)
    }

    /// Right-aligns `value` in a field of at least `width` characters.
    pub fn push_int_padded(&mut self, value: i32, width: usize) -> &mut Self {
        // Sign plus ten digits.
        let mut digits = [0; 11];
        let mut start = digits.len();
        let mut rest = value.unsigned_abs();
        loop {
            start -= 1;
            digits[start] = b'0' + (rest % 10) as u8;
            rest /= 10;
            if rest == 0 {
                break;
            }
        }
        if value < 0 {
            start -= 1;
            digits[start] = b'-';
        }
        for _ in digits.len() - start..width {
            self.push_str(" ");
        }
        for &byte in &digits[start..] {
            if self.len < N {
                self.bytes[self.len] = byte;
                self.len += 1;
            }
        }
        self
    }

    pub fn as_bytes(&self) -> &[u8] {
        &self.bytes[..self.len]
    }

    pub fn as_str(&self) -> &str {
        // Only ASCII is ever stored.
        core::str::from_utf8(self.as_bytes()).unwrap_or_default()
    }
}

#[cfg(test)]
mod tests {
    use super::Line;

    #[test]
    fn formats_integers_and_truncates() {
        let mut line = Line::<32>::new();
        line.push_int(0).push_str(",").push_int(i32::MIN);
        line.push_int_padded(-7, 4).push_int_padded(12_345, 2);
        assert_eq!(line.as_str(), "0,-2147483648  -712345");

        let mut short = Line::<4>::new();
        short.push_str("ab").push_int(1_234);
        assert_eq!(short.as_str(), "ab12");
    }
}

/// Define a single-byte register in bank 0 with to_byte/from_byte methods.
#[macro_export]
macro_rules! impl_register_byte_bank0 {
    ($ty:ty, $addr:expr, rw) => {
        impl_register_byte_bank0!($ty, $addr, read);
        impl_register_byte_bank0!($ty, $addr, write);
    };
    ($ty:ty, $addr:expr, read) => {
        impl ReadableRegister for $ty {
            const ADDRESS: Register = $addr;
            const WIDTH: Width = Width::Byte;
            fn decode(bytes: &[u8]) -> Option<Self> {
                bytes.first().map(|&b| Self::from_byte(b))
            }
        }
    };
    ($ty:ty, $addr:expr, write) => {
        impl WritableRegister for $ty {
            const ADDRESS: Register = $addr;
            const WIDTH: Width = Width::Byte;
            fn encode(&self, buf: &mut [u8; 2]) -> usize {
                buf[0] = self.to_byte();
                1
            }
        }
    };
}

#[macro_export]
macro_rules! impl_register_byte_bank1 {
    ($ty:ty, $addr:expr, rw) => {
        impl_register_byte_bank1!($ty, $addr, read);
        impl_register_byte_bank1!($ty, $addr, write);
    };
    ($ty:ty, $addr:expr, read) => {
        impl ReadableRegister for $ty {
            const ADDRESS: Register = $addr;
            const WIDTH: Width = Width::Byte;
            fn decode(bytes: &[u8]) -> Option<Self> {
                bytes.first().map(|&b| Self::from_byte(b))
            }
        }
    };
    ($ty:ty, $addr:expr, write) => {
        impl WritableRegister for $ty {
            const ADDRESS: Register = $addr;
            const WIDTH: Width = Width::Byte;
            fn encode(&self, buf: &mut [u8; 2]) -> usize {
                buf[0] = self.to_byte();
                1
            }
        }
    };
}

#[macro_export]
macro_rules! impl_register_word_bank0 {
    ($ty:ty, $addr_low:expr, rw) => {
        impl_register_word_bank0!($ty, $addr_low, read);
        impl_register_word_bank0!($ty, $addr_low, write);
    };
    ($ty:ty, $addr_low:expr, read) => {
        impl ReadableRegister for $ty {
            const ADDRESS: Register = $addr_low;
            const WIDTH: Width = Width::Word;

            fn decode(bytes: &[u8]) -> Option<Self> {
                if bytes.len() < 2 {
                    return None;
                }
                Some(Self::from_le_bytes([bytes[0], bytes[1]]))
            }
        }
    };
    ($ty:ty, $addr_low:expr, write) => {
        impl WritableRegister for $ty {
            const ADDRESS: Register = $addr_low;
            const WIDTH: Width = Width::Word;

            fn encode(&self, buf: &mut [u8; 2]) -> usize {
                let bytes = self.to_le_bytes();
                buf[0] = bytes[0];
                buf[1] = bytes[1];
                2
            }
        }
    };
}

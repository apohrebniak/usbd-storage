use crate::DummyUsbBus;
use usb_device::class_prelude::EndpointAddress;

pub mod bbb;
pub mod scsi;

pub const PACKET_SIZE: [u16; 4] = [8, 16, 32, 64];

pub enum Step<CLASS> {
    /// Read/Write data on the Host side
    Host(fn(&DummyUsbBus) -> ()),
    /// Drive Device until no pending IO operations left
    DriveBus,
    /// Handle a command on the Device side
    Dev(fn(&mut CLASS) -> ()),
    /// Assert enpoint is STALLed
    AssertEpStalled(EndpointAddress),
    /// Assert enpoint is NOT STALLed
    AssertEpUnstalled(EndpointAddress),
}

// perhaps not the best way, but it's easier than battling against escaped borrows in closures
#[macro_export]
macro_rules! run_on_scsi_bbb_bus {
    { $steps:expr } => {
        use common;
        use usb_device::bus::UsbBus;

        for packet_size in common::PACKET_SIZE {
            let steps = $steps;

            let mut io_buf = [0u8; 1024];
            let dummy_bus = DummyUsbBus::new();
            let usb_bus = UsbBusAllocator::new(dummy_bus.clone());
            let mut scsi = Scsi::new(&usb_bus, packet_size, 0, io_buf.as_mut_slice()).unwrap();
            let mut device = UsbDeviceBuilder::new(&usb_bus, UsbVidPid(0xabcd, 0xabcd)).build();

            for step in &steps {
                match step {
                    Step::DriveBus => {
                        loop {
                            if !device.poll(&mut [&mut scsi]) {
                                break;
                            }
                        }
                    }
                    Step::Host(func) => {
                        func(&dummy_bus);
                    }
                    Step::Dev(func) => {
                        func(&mut scsi)
                    }
                    Step::AssertEpStalled(ep) => {
                        assert!(dummy_bus.is_stalled(ep.clone()));
                    }
                    Step::AssertEpUnstalled(ep) => {
                        assert!(!dummy_bus.is_stalled(ep.clone()));
                    }
                }
            }
        }
    };
}

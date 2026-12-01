mod common;

use crate::common::Step;
use crate::common::bbb::{Cbw, CommandStatus, Csw, DataDirection, DummyUsbBus, setup};
use crate::common::bbb::{EP_BULK_IN_ADDR, EP_BULK_OUT_ADDR};
use crate::common::scsi::cmd_into_bytes;
use usb_device::bus::UsbBusAllocator;
use usb_device::class_prelude::EndpointAddress;
use usb_device::device::{UsbDeviceBuilder, UsbVidPid};
use usbd_storage::subclass::scsi::{Scsi, ScsiCommand};
use usbd_storage::transport::bbb::BulkOnly;
use usbd_storage::transport::bbb::CLASS_SPECIFIC_BULK_ONLY_MASS_STORAGE_RESET;

#[test]
fn should_fail_reading_data_from_host_with_bytes_processed() {
    run_on_scsi_bbb_bus! { [
        Step::Host(|bus| {
            let cbw = Cbw {
                data_transfer_len: 512,
                direction: DataDirection::Out,
                block: cmd_into_bytes(ScsiCommand::Write { lba: 0, len: 1 }),
            };
            bus.write_cbw(cbw);
            bus.ep_out_write([0u8; 512].as_slice()); // host has written a block
        }),
        Step::DriveBus,
        Step::Dev(|scsi: &mut Scsi<BulkOnly<DummyUsbBus, &mut [u8]>>| {
                scsi.poll_command(|cmd| Ok(cmd.fail(512))).unwrap(); // processed all data
            },
        ),
        Step::DriveBus,
        Step::Host(|bus| {
            let expected_csw = Csw {
                data_transfer_len: 0, // processed all data
                status: CommandStatus::Failed,
            };
            assert_eq!(bus.read_csw(), expected_csw);
        }),
    ] }
}

#[test]
fn should_fail_reading_data_from_host_without_bytes_processed() {
    run_on_scsi_bbb_bus! { [
        Step::Host(|bus| {
            let cbw = Cbw {
                data_transfer_len: 512,
                direction: DataDirection::Out,
                block: cmd_into_bytes(ScsiCommand::Write { lba: 0, len: 1 }),
            };
            bus.write_cbw(cbw);
            bus.ep_out_write([0u8; 512].as_slice()); // host has written a block
        }),
        Step::DriveBus,
        Step::Dev(
            |scsi: &mut Scsi<BulkOnly<DummyUsbBus, &mut [u8]>>| {
                scsi.poll_command(|cmd| Ok(cmd.fail_phase())).unwrap();
            },
        ),
        Step::DriveBus,
        Step::Host(|bus| {
            let expected_csw = Csw {
                data_transfer_len: 512, // no data has been processed
                status: CommandStatus::PhaseError,
            };
            assert_eq!(bus.read_csw(), expected_csw);
        }),
    ] }
}

#[test]
fn should_pass_reading_data_from_host_with_bytes_processed() {
    run_on_scsi_bbb_bus! { [
        Step::Host(|bus| {
            let cbw = Cbw {
                data_transfer_len: 512,
                direction: DataDirection::Out,
                block: cmd_into_bytes(ScsiCommand::Write { lba: 0, len: 1 }),
            };
            bus.write_cbw(cbw);
            bus.ep_out_write([0u8; 512].as_slice()); // host has written a block
        }),
        Step::DriveBus,
        Step::Dev(
            |scsi: &mut Scsi<BulkOnly<DummyUsbBus, &mut [u8]>>| {
                scsi.poll_command(|cmd| Ok(cmd.pass(512))).unwrap(); // processed all data
            },
        ),
        Step::DriveBus,
        Step::Host(|bus| {
            let expected_csw = Csw {
                data_transfer_len: 0, // processed all data
                status: CommandStatus::Passed,
            };
            assert_eq!(bus.read_csw(), expected_csw);
        }),
    ] }
}

#[test]
fn should_phase_fail_reading_data_from_host_trying_to_pass_without_bytes_read() {
    run_on_scsi_bbb_bus! { [
        Step::Host(|bus| {
            let cbw = Cbw {
                data_transfer_len: 512,
                direction: DataDirection::Out,
                block: cmd_into_bytes(ScsiCommand::Write { lba: 0, len: 1 }),
            };
            bus.write_cbw(cbw);
            bus.ep_out_write([0u8; 512].as_slice()); // host has written a block
        }),
        Step::DriveBus,
        Step::Dev(
            |scsi: &mut Scsi<BulkOnly<DummyUsbBus, &mut [u8]>>| {
                scsi.poll_command(|cmd| Ok(cmd.fail_phase())).unwrap();
            },
        ),
        Step::DriveBus,
        Step::Host(|bus| {
            let expected_csw = Csw {
                data_transfer_len: 512,
                status: CommandStatus::PhaseError,
            };
            assert_eq!(bus.read_csw(), expected_csw);
        }),
    ] }
}

#[test]
fn should_fail_in_the_middle_writing_data_to_host() {
    run_on_scsi_bbb_bus! { [
        Step::Host(|bus| {
            let cbw = Cbw {
                data_transfer_len: 512,
                direction: DataDirection::In,
                block: cmd_into_bytes(ScsiCommand::Read { lba: 0, len: 1 }),
            };
            bus.write_cbw(cbw);
        }),
        Step::DriveBus,
        Step::Dev(
            |scsi: &mut Scsi<BulkOnly<DummyUsbBus, &mut [u8]>>| {
                scsi.poll_command(|mut cmd| {
                    assert_eq!(256, cmd.write_data([0xFFu8; 256].as_slice()).unwrap());
                    Ok(cmd.fail(256)) // processed some data
                }).unwrap();
            },
        ),
        Step::DriveBus,
        Step::Host(|bus| {
            // skip all data bytes
            let mut data_bytes_read = 0;
            while data_bytes_read != 512 {
                data_bytes_read += bus.ep_in_read_packet().unwrap().len();
            }

            let expected_csw = Csw {
                data_transfer_len: 256, // processed part
                status: CommandStatus::Failed,
            };
            assert_eq!(bus.read_csw(), expected_csw);
        }),
    ] }
}

#[test]
fn should_support_reset_recovery() {
    run_on_scsi_bbb_bus! { [
        Step::AssertEpUnstalled(EndpointAddress::from(EP_BULK_IN_ADDR)),
        Step::AssertEpUnstalled(EndpointAddress::from(EP_BULK_OUT_ADDR)),
        Step::Host(|bus| {
            let bad_cbw = Cbw {
                data_transfer_len: 0,
                direction: DataDirection::NotExpected,
                block: vec![0x00],
            };
            let mut bad_cbw_bytes = bad_cbw.into_bytes();
            bad_cbw_bytes[0] ^= 0xFF; // corrupt dCBWSignature

            bus.ep_out_write(&bad_cbw_bytes);
        }),
        Step::DriveBus,
        Step::Dev(|scsi: &mut Scsi<BulkOnly<DummyUsbBus, &mut [u8]>>| {
            scsi.poll_command(|_| {
                panic!("unexpected command");
            }).unwrap();
        }),
        Step::AssertEpStalled(EndpointAddress::from(EP_BULK_IN_ADDR)),
        Step::AssertEpStalled(EndpointAddress::from(EP_BULK_OUT_ADDR)),
        Step::Host(|bus| {
            let reset_recovery = setup(0x21, CLASS_SPECIFIC_BULK_ONLY_MASS_STORAGE_RESET, 0, 0, 0);
            bus.write_control_setup(&reset_recovery);
        }),
        Step::DriveBus,
        Step::AssertEpStalled(EndpointAddress::from(EP_BULK_IN_ADDR)),
        Step::AssertEpStalled(EndpointAddress::from(EP_BULK_OUT_ADDR)),
        Step::Host(|bus| {
            let reset_recovery = setup(0x02, 0x01, 0, u16::from(EP_BULK_IN_ADDR), 0);
            bus.write_control_setup(&reset_recovery);
        }),
        Step::DriveBus,
        Step::AssertEpUnstalled(EndpointAddress::from(EP_BULK_IN_ADDR)),
        Step::AssertEpStalled(EndpointAddress::from(EP_BULK_OUT_ADDR)),
        Step::Host(|bus| {
            let reset_recovery = setup(0x02, 0x01, 0, u16::from(EP_BULK_OUT_ADDR), 0);
            bus.write_control_setup(&reset_recovery);
        }),
        Step::DriveBus,
        Step::AssertEpUnstalled(EndpointAddress::from(EP_BULK_IN_ADDR)),
        Step::AssertEpUnstalled(EndpointAddress::from(EP_BULK_OUT_ADDR)),
        Step::Host(|bus| {
            let cbw = Cbw {
                data_transfer_len: 0,
                direction: DataDirection::NotExpected,
                block: vec![0x12]
            };
            bus.ep_out_write(&cbw.into_bytes());
        }),
        Step::DriveBus,
        Step::Dev(|scsi| {
            scsi.poll_command(|cmd|Ok(cmd.pass(0))).unwrap();
        })
    ]}
}

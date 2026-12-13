use std::assert_matches;
use std::collections::VecDeque;
use std::sync::{Arc, Mutex};
use usb_device::bus::{PollResult, UsbBus};
use usb_device::class_prelude::{EndpointAddress, EndpointType};
use usb_device::{UsbDirection, UsbError};

const MAX_CB_LEN: u8 = 16;
const CSW_LEN: u8 = 13;

// Must be kept in sync with the implementation
pub const EP_CTRL_ADDR: u8 = 0x00;
pub const EP_BULK_IN_ADDR: u8 = 0x01;
pub const EP_BULK_OUT_ADDR: u8 = 0x02;

#[derive(Debug, Eq, PartialEq)]
pub enum CommandStatus {
    Passed = 0x00,
    Failed = 0x01,
    PhaseError = 0x02,
}

#[allow(dead_code)]
pub enum DataDirection {
    Out,
    In,
    NotExpected,
}
pub struct Cbw {
    pub data_transfer_len: u32,
    pub direction: DataDirection,
    pub block: Vec<u8>,
}

impl Cbw {
    pub fn into_bytes(self) -> Vec<u8> {
        const CBW_SIGNATURE_LE: [u8; 4] = 0x43425355u32.to_le_bytes();

        assert!((1..=16).contains(&self.block.len()));

        let mut bytes = vec![];
        bytes.extend_from_slice(CBW_SIGNATURE_LE.as_slice()); // signature
        bytes.extend_from_slice([0u8; 4].as_slice()); //tag
        bytes.extend_from_slice(self.data_transfer_len.to_le_bytes().as_slice()); // data transfer len

        let direction = match self.direction {
            DataDirection::In => 1_u8 << 7,
            DataDirection::Out | DataDirection::NotExpected => 0u8,
        };
        bytes.push(direction); // direction
        bytes.push(0); // lun
        bytes.push(self.block.len() as u8); // block size

        let mut block = vec![0u8; MAX_CB_LEN as usize];
        block.as_mut_slice()[..self.block.len()].copy_from_slice(self.block.as_slice());
        bytes.extend_from_slice(block.as_slice()); // block

        bytes
    }
}

#[derive(Debug, Eq, PartialEq)]
pub struct Csw {
    pub(crate) data_transfer_len: u32,
    pub(crate) status: CommandStatus,
}

impl Csw {
    pub fn from_bytes(bytes: &[u8]) -> Self {
        assert_eq!(CSW_LEN as usize, bytes.len());

        let data_transfer_len = u32::from_le_bytes(bytes[8..12].try_into().unwrap());
        let status = match bytes[12] {
            0x00 => CommandStatus::Passed,
            0x01 => CommandStatus::Failed,
            0x02 => CommandStatus::PhaseError,
            _ => panic!("invalid status code"),
        };

        Self {
            data_transfer_len,
            status,
        }
    }
}

enum Ep {
    Control(ControlEp),
    Bulk(BulkEp),
}

struct ControlEp {
    state: ControlState,
}

impl ControlEp {
    fn new() -> Self {
        Self {
            state: ControlState::SetupPending,
        }
    }
}

#[derive(Debug)]
enum ControlState {
    SetupPending,
    SetupReceived(Vec<u8>),
}

#[derive(Debug)]
struct BulkEp {
    addr: EndpointAddress,
    max_packet_size: u16,
    stalled: bool,
    pending: bool,
    bytes_written: usize,
    bytes_read: usize,
    fifo: VecDeque<Vec<u8>>,
}

impl BulkEp {
    fn new(addr: EndpointAddress, max_packet_size: u16) -> Self {
        Self {
            addr,
            max_packet_size,
            stalled: false,
            pending: false,
            bytes_written: 0,
            bytes_read: 0,
            fifo: VecDeque::new(),
        }
    }

    pub fn write_packet(&mut self, bytes: &[u8]) {
        assert!(bytes.len() <= self.max_packet_size as usize);
        self.fifo.push_back(bytes.to_vec());
        self.bytes_written += bytes.len();
        if let UsbDirection::In = self.addr.direction() {
            self.pending = true;
        }
    }

    pub fn read_packet(&mut self) -> Option<Vec<u8>> {
        let packet = self.fifo.pop_front();
        if let Some(packet) = packet.as_ref() {
            self.bytes_read += packet.len();
        }
        packet
    }

    pub fn write_many(&mut self, bytes: &[u8]) {
        for packet in bytes.chunks(self.max_packet_size as usize) {
            self.write_packet(packet)
        }
    }

    pub fn read_many(&mut self) -> Vec<Vec<u8>> {
        let mut result = Vec::new();
        while let Some(packet) = self.read_packet() {
            result.push(packet);
        }
        result
    }
}

#[derive(Clone)]
pub struct DummyUsbBus {
    inner: Arc<Mutex<DummyUsbBusInner>>,
}

impl DummyUsbBus {
    pub fn new() -> Self {
        Self {
            inner: Arc::new(Mutex::new(DummyUsbBusInner::new())),
        }
    }

    pub fn ep_out_write(&self, bytes: &[u8]) {
        let mut inner = self.inner.lock().unwrap();

        let Ep::Bulk(ep) = &mut inner.eps[EP_BULK_OUT_ADDR as usize] else {
            panic!();
        };
        ep.write_many(bytes);
    }

    pub fn ep_in_read(&self) -> Vec<Vec<u8>> {
        let mut inner = self.inner.lock().unwrap();
        let Ep::Bulk(ep) = &mut inner.eps[EP_BULK_IN_ADDR as usize] else {
            panic!();
        };
        ep.read_many()
    }

    pub fn ep_in_read_packet(&self) -> Option<Vec<u8>> {
        let mut inner = self.inner.lock().unwrap();
        let Ep::Bulk(ep) = &mut inner.eps[EP_BULK_IN_ADDR as usize] else {
            panic!();
        };
        ep.read_packet()
    }

    pub fn write_control_setup(&self, packet: &[u8]) {
        let mut inner = self.inner.lock().unwrap();

        let Ep::Control(ep0) = &mut inner.eps[0] else {
            panic!();
        };
        ep0.state = ControlState::SetupReceived(packet.to_vec());
    }

    pub fn read_csw(&self) -> Csw {
        let bytes = self.ep_in_read().into_iter().flatten().collect::<Vec<_>>();
        Csw::from_bytes(&bytes)
    }

    pub fn write_cbw(&self, cbw: Cbw) {
        self.ep_out_write(&cbw.into_bytes());
    }

    /// Bytes written and read so far on the bulk IN and bulk OUT endpoints, to detect
    /// that polling has stopped moving data
    #[cfg(feature = "transfer")]
    pub fn bytes_processed(&self) -> [usize; 4] {
        let inner = self.inner.lock().unwrap();
        let (Ep::Bulk(ep_in), Ep::Bulk(ep_out)) = (
            &inner.eps[EP_BULK_IN_ADDR as usize],
            &inner.eps[EP_BULK_OUT_ADDR as usize],
        ) else {
            panic!("bulk endpoints expected");
        };
        [
            ep_in.bytes_written,
            ep_in.bytes_read,
            ep_out.bytes_written,
            ep_out.bytes_read,
        ]
    }

    /// How many bytes the device has read from the OUT endpoint
    #[cfg(feature = "transfer")]
    pub fn out_bytes_read(&self) -> usize {
        self.bytes_processed()[3]
    }

    /// Takes everything the host has sent and the device has not read, as a DMA
    /// transfer on the OUT endpoint would
    #[cfg(feature = "transfer")]
    pub fn take_out_data(&self) -> Vec<u8> {
        let mut inner = self.inner.lock().unwrap();
        let Ep::Bulk(ep) = &mut inner.eps[EP_BULK_OUT_ADDR as usize] else {
            panic!("bulk OUT endpoint expected");
        };
        ep.read_many().concat()
    }
}

/// A SETUP packet: bmRequestType, bRequest, wValue, wIndex, wLength
pub fn setup(request_type: u8, request: u8, value: u16, index: u16, length: u16) -> [u8; 8] {
    let mut packet = [0u8; 8];
    packet[0] = request_type;
    packet[1] = request;
    packet[2..4].copy_from_slice(&value.to_le_bytes());
    packet[4..6].copy_from_slice(&index.to_le_bytes());
    packet[6..8].copy_from_slice(&length.to_le_bytes());
    packet
}

struct DummyUsbBusInner {
    enabled: bool,
    eps: Vec<Ep>,
}

impl DummyUsbBusInner {
    fn new() -> Self {
        Self {
            enabled: false,
            eps: vec![Ep::Control(ControlEp::new())],
        }
    }
}

impl UsbBus for DummyUsbBus {
    fn alloc_ep(
        &mut self,
        ep_dir: UsbDirection,
        ep_addr: Option<EndpointAddress>,
        ep_type: EndpointType,
        max_packet_size: u16,
        _interval: u8,
    ) -> usb_device::Result<EndpointAddress> {
        assert!(!self.inner.lock().unwrap().enabled);

        if let Some(ep_addr) = ep_addr {
            assert_eq!(ep_addr.index(), EP_CTRL_ADDR as usize);
            return Ok(ep_addr);
        }

        assert_matches!(ep_type, EndpointType::Bulk);

        let mut inner = self.inner.lock().unwrap();
        let next_ep_idx = inner.eps.len();
        let addr = EndpointAddress::from_parts(next_ep_idx, ep_dir);
        let ep = Ep::Bulk(BulkEp::new(addr, max_packet_size));
        inner.eps.push(ep);
        Ok(addr)
    }

    fn enable(&mut self) {
        self.inner.lock().unwrap().enabled = true;
    }

    fn reset(&self) {}

    fn set_device_address(&self, _addr: u8) {}

    // called per packet
    fn write(&self, ep_addr: EndpointAddress, buf: &[u8]) -> usb_device::Result<usize> {
        let mut inner = self.inner.lock().unwrap();
        let Some(ep) = inner.eps.get_mut(ep_addr.index() as usize) else {
            return Err(UsbError::InvalidEndpoint);
        };

        if let Ep::Bulk(ep) = ep {
            ep.write_packet(buf);
        }

        Ok(buf.len())
    }

    // called per packet
    fn read(&self, ep_addr: EndpointAddress, buf: &mut [u8]) -> usb_device::Result<usize> {
        let mut inner = self.inner.lock().unwrap();

        let Some(ep) = &mut inner.eps.get_mut(ep_addr.index() as usize) else {
            return Err(UsbError::InvalidEndpoint);
        };

        match ep {
            Ep::Control(ep) => {
                assert_eq!(ep_addr.index(), 0);
                match &mut ep.state {
                    ControlState::SetupReceived(packet) => {
                        buf[..packet.len()].copy_from_slice(&packet);
                        let result = Ok(packet.len());
                        ep.state = ControlState::SetupPending;
                        result
                    }
                    other => panic!("cannot read when ep0 in {other:?}"),
                }
            }
            Ep::Bulk(ep) => match ep.read_packet() {
                None => Err(UsbError::WouldBlock),
                Some(packet) => {
                    buf[..packet.len()].copy_from_slice(&packet);
                    Ok(packet.len())
                }
            },
        }
    }

    fn set_stalled(&self, ep_addr: EndpointAddress, stalled: bool) {
        let mut inner = self.inner.lock().unwrap();
        if let Ep::Bulk(ep) = &mut inner.eps[ep_addr.index() as usize] {
            ep.stalled = stalled;
        };
    }

    fn is_stalled(&self, ep_addr: EndpointAddress) -> bool {
        let inner = self.inner.lock().unwrap();
        let Ep::Bulk(ep) = &inner.eps[ep_addr.index() as usize] else {
            return false; // assume ep0 is never stalled
        };
        ep.stalled
    }

    fn suspend(&self) {}

    fn resume(&self) {}

    fn poll(&self) -> PollResult {
        let mut ep_out = 0;
        let mut ep_in_complete = 0;
        let mut ep_setup = 0;

        let mut inner = self.inner.lock().unwrap();

        // ep0
        let Ep::Control(ep0) = &inner.eps[0] else {
            panic!("ep0 must be ctrl");
        };
        match ep0.state {
            ControlState::SetupReceived(_) => {
                ep_setup |= 1;
            }
            _ => {}
        }

        // rest
        for ep in inner.eps.iter_mut().skip(1) {
            if let Ep::Bulk(ep) = ep {
                match ep.addr.direction() {
                    UsbDirection::In => {
                        ep_in_complete |= u16::from(ep.pending) << ep.addr.index();
                        ep.pending = false;
                    }
                    UsbDirection::Out => {
                        ep_out |= u16::from(!ep.fifo.is_empty()) << ep.addr.index();
                    }
                }
            }
        }

        if (ep_out | ep_in_complete | ep_setup) == 0 {
            PollResult::None
        } else {
            PollResult::Data {
                ep_out,
                ep_in_complete,
                ep_setup,
            }
        }
    }
}

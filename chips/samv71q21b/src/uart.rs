// Licensed under the Apache License, Version 2.0 or the MIT License.
// SPDX-License-Identifier: Apache-2.0 OR MIT
// Copyright Tock Contributors 2026.

//! USART1 driver for SAMV71Q21B.
//!
//! Pins: RXD = PA21 (Peripheral A), TXD = PB4 (Peripheral D). On the SAMV71
//! Xplained Ultra they go to the EDBG USB-to-UART bridge. On Chameleon they go
//! to the LIN A transceiver.
//!
//! Two modes, one at a time:
//!   - UART, through the `hil::uart` traits.
//!   - LIN master (`lin_master_enable`, `lin_publish`, `lin_subscribe`). The
//!     USART generates the break, the sync field, the identifier parity and
//!     the checksum in hardware (US_MR.USART_MODE = LIN_MASTER). While LIN is
//!     on, the UART calls return BUSY.

use core::cell::Cell;

use kernel::ErrorCode;
use kernel::hil;
use kernel::utilities::StaticRef;
use kernel::utilities::cells::{OptionalCell, TakeCell};
use kernel::utilities::registers::interfaces::{Readable, Writeable};
use kernel::utilities::registers::{
    ReadOnly, ReadWrite, WriteOnly, register_bitfields, register_structs,
};

use crate::xdmac::{self, Xdmac};

// ---------------------------------------------------------------------------
// Register layout (identical to SAM4L USART – same Microchip IP)
// ---------------------------------------------------------------------------

register_structs! {
    UsartRegisters {
        (0x000 => cr:   WriteOnly<u32, Cr::Register>),
        (0x004 => mr:   ReadWrite<u32, Mr::Register>),
        (0x008 => ier:  WriteOnly<u32, Ir::Register>),
        (0x00C => idr:  WriteOnly<u32, Ir::Register>),
        (0x010 => imr:  ReadOnly<u32,  Ir::Register>),
        (0x014 => csr:  ReadOnly<u32,  Csr::Register>),
        (0x018 => rhr:  ReadOnly<u32,  Rhr::Register>),
        (0x01C => thr:  WriteOnly<u32, Thr::Register>),
        (0x020 => brgr: ReadWrite<u32, Brgr::Register>),
        (0x024 => rtor: ReadWrite<u32, Rtor::Register>),
        (0x028 => _reserved0),
        (0x054 => linmr: ReadWrite<u32, Linmr::Register>),
        (0x058 => linir: ReadWrite<u32, Linir::Register>),
        (0x05C => linbrr: ReadOnly<u32>),
        (0x060 => _reserved1),
        (0x100 => @END),
    }
}

register_bitfields![u32,
    Cr [
        RSTRX  OFFSET(2)  NUMBITS(1) [],
        RSTTX  OFFSET(3)  NUMBITS(1) [],
        RXEN   OFFSET(4)  NUMBITS(1) [],
        RXDIS  OFFSET(5)  NUMBITS(1) [],
        TXEN   OFFSET(6)  NUMBITS(1) [],
        TXDIS  OFFSET(7)  NUMBITS(1) [],
        RSTSTA OFFSET(8)  NUMBITS(1) [],
        STTTO  OFFSET(11) NUMBITS(1) [],
        /// LIN mode only: abort the frame in progress.
        LINABT OFFSET(20) NUMBITS(1) [],
    ],
    Mr [
        USART_MODE OFFSET(0) NUMBITS(4) [
            Normal    = 0,
            LinMaster = 0xA,
        ],
        USCLKS OFFSET(4) NUMBITS(2) [
            Mck    = 0,
            MckDiv = 1,
        ],
        CHRL OFFSET(6) NUMBITS(2) [
            Bits8 = 3,
        ],
        PAR OFFSET(9) NUMBITS(3) [
            Even  = 0,
            Odd   = 1,
            None  = 4,
        ],
        NBSTOP OFFSET(12) NUMBITS(2) [
            One = 0,
            Two = 2,
        ],
        OVER OFFSET(19) NUMBITS(1) [
            X16 = 0,
            X8  = 1,
        ],
    ],
    Ir [
        RXRDY   OFFSET(0) NUMBITS(1) [],
        TXRDY   OFFSET(1) NUMBITS(1) [],
        OVRE    OFFSET(5) NUMBITS(1) [],
        FRAME   OFFSET(6) NUMBITS(1) [],
        PARE    OFFSET(7) NUMBITS(1) [],
        TIMEOUT OFFSET(8) NUMBITS(1) [],
        TXEMPTY OFFSET(9) NUMBITS(1) [],
        LINBK   OFFSET(13) NUMBITS(1) [],
        LINID   OFFSET(14) NUMBITS(1) [],
        LINTC   OFFSET(15) NUMBITS(1) [],
        LINBE   OFFSET(25) NUMBITS(1) [],
        LINISFE OFFSET(26) NUMBITS(1) [],
        LINIPE  OFFSET(27) NUMBITS(1) [],
        LINCE   OFFSET(28) NUMBITS(1) [],
        LINSNRE OFFSET(29) NUMBITS(1) [],
        LINSTE  OFFSET(30) NUMBITS(1) [],
        LINHTE  OFFSET(31) NUMBITS(1) [],
    ],
    Csr [
        RXRDY   OFFSET(0) NUMBITS(1) [],
        TXRDY   OFFSET(1) NUMBITS(1) [],
        OVRE    OFFSET(5) NUMBITS(1) [],
        FRAME   OFFSET(6) NUMBITS(1) [],
        PARE    OFFSET(7) NUMBITS(1) [],
        TIMEOUT OFFSET(8) NUMBITS(1) [],
        TXEMPTY OFFSET(9) NUMBITS(1) [],
        LINBK   OFFSET(13) NUMBITS(1) [],
        LINID   OFFSET(14) NUMBITS(1) [],
        LINTC   OFFSET(15) NUMBITS(1) [],
        LINBE   OFFSET(25) NUMBITS(1) [],
        LINISFE OFFSET(26) NUMBITS(1) [],
        LINIPE  OFFSET(27) NUMBITS(1) [],
        LINCE   OFFSET(28) NUMBITS(1) [],
        LINSNRE OFFSET(29) NUMBITS(1) [],
        LINSTE  OFFSET(30) NUMBITS(1) [],
        LINHTE  OFFSET(31) NUMBITS(1) [],
    ],
    Rhr [
        RXCHR OFFSET(0) NUMBITS(9) [],
    ],
    Thr [
        TXCHR OFFSET(0) NUMBITS(9) [],
    ],
    Brgr [
        CD OFFSET(0)  NUMBITS(16) [],
        FP OFFSET(16) NUMBITS(3)  [],
    ],
    Rtor [
        TO OFFSET(0) NUMBITS(17) [],
    ],
    Linmr [
        NACT OFFSET(0) NUMBITS(2) [
            Publish   = 0,
            Subscribe = 1,
            Ignore    = 2,
        ],
        PARDIS OFFSET(2) NUMBITS(1) [],
        CHKDIS OFFSET(3) NUMBITS(1) [],
        /// 0 = LIN 2.x enhanced checksum (PID included), 1 = LIN 1.3 classic.
        /// The PAC docs do not give the enumeration; confirmed on the bus.
        CHKTYP OFFSET(4) NUMBITS(1) [
            Enhanced = 0,
            Classic  = 1,
        ],
        /// 0: response length is DLC + 1. 1: from the identifier (LIN 1.x).
        DLM OFFSET(5) NUMBITS(1) [],
        FSDIS OFFSET(6) NUMBITS(1) [],
        WKUPTYP OFFSET(7) NUMBITS(1) [],
        DLC OFFSET(8) NUMBITS(8) [],
        PDCM OFFSET(16) NUMBITS(1) [],
        SYNCDIS OFFSET(17) NUMBITS(1) [],
    ],
    Linir [
        IDCHR OFFSET(0) NUMBITS(8) [],
    ],
];

// ---------------------------------------------------------------------------
// LIN master: public types
// ---------------------------------------------------------------------------

/// Which checksum a frame carries.
#[derive(Copy, Clone, PartialEq, Debug)]
pub enum LinChecksum {
    /// LIN 1.3: data bytes only.
    Classic,
    /// LIN 2.x: protected identifier and data bytes. Diagnostic frames
    /// (0x3C, 0x3D) always use classic, whatever the caller asks for.
    Enhanced,
}

/// Error bits reported with a finished frame. Bits 0-6 are US_CSR[31:25]
/// shifted down; the rest are this driver's own.
pub mod lin_error {
    pub const BIT: u32 = 1 << 0; // LINBE: read back differs from sent
    pub const SYNC_FIELD: u32 = 1 << 1; // LINISFE
    pub const ID_PARITY: u32 = 1 << 2; // LINIPE
    pub const CHECKSUM: u32 = 1 << 3; // LINCE
    pub const NO_RESPONSE: u32 = 1 << 4; // LINSNRE: slave did not answer
    pub const SYNC_TOLERANCE: u32 = 1 << 5; // LINSTE
    pub const HEADER_TIMEOUT: u32 = 1 << 6; // LINHTE
    pub const OVERRUN: u32 = 1 << 7; // OVRE or FRAME on a response byte
    pub const ABORTED: u32 = 1 << 8; // lin_abort()
    pub const SHORT: u32 = 1 << 9; // LINTC with fewer bytes than asked
}

/// Told when a LIN frame finishes, with the buffer it was given. For a
/// subscribed frame `len` is the number of response bytes received.
/// `errors` is 0 on success, else `lin_error` bits.
pub trait LinClient {
    fn frame_done(&self, id: u8, buffer: &'static mut [u8], len: usize, errors: u32);
}

#[derive(Copy, Clone, PartialEq)]
enum LinState {
    Off,
    Idle,
    Publishing,
    Subscribing,
}

// ---------------------------------------------------------------------------
// Driver
// ---------------------------------------------------------------------------

const USART1_BASE: StaticRef<UsartRegisters> =
    unsafe { StaticRef::new(0x4002_8000 as *const UsartRegisters) };

/// USART1 peripheral ID (for PMC clock enable).
pub const USART1_PID: u32 = 14;

// MCK = 150 MHz after PMC setup.
const MCK_HZ: u32 = 150_000_000;

/// USART1 RHR physical address (source for DMA receive).
const USART1_RHR_ADDR: u32 = 0x4002_8018;

/// Multiplier applied to the interbyte_timeout value (u8) before
/// programming into the 17-bit RTOR register.
///
/// A larger RTOR value
/// tolerates gaps introduced by the EDBG USB-CDC bridge between USB
/// packets, preventing premature timeout during multi-packet commands
/// like WritePage. With DMA receive the CPU is not in the data path,
/// so a moderate multiplier suffices.
const RTOR_MULTIPLIER: u32 = 5;

#[derive(Copy, Clone, PartialEq)]
enum TxState {
    Idle,
    Sending,
    WaitingEmpty,
}

#[derive(Copy, Clone, PartialEq)]
enum RxState {
    Idle,
    Receiving,
    ReceivingDma,
}

pub struct Usart1<'a> {
    regs: StaticRef<UsartRegisters>,
    tx_client: OptionalCell<&'a dyn hil::uart::TransmitClient>,
    rx_client: OptionalCell<&'a dyn hil::uart::ReceiveClient>,
    tx_buffer: TakeCell<'static, [u8]>,
    tx_len: Cell<usize>,
    tx_pos: Cell<usize>,
    tx_state: Cell<TxState>,
    /// Transmit a whole buffer per TXRDY interrupt rather than a byte; set
    /// for baud rates of 460800 and up (see handle_interrupt).
    fast_tx: Cell<bool>,
    rx_buffer: TakeCell<'static, [u8]>,
    rx_len: Cell<usize>,
    rx_pos: Cell<usize>,
    rx_state: Cell<RxState>,
    xdmac: OptionalCell<&'static Xdmac>,
    lin_state: Cell<LinState>,
    lin_client: OptionalCell<&'a dyn LinClient>,
    lin_buffer: TakeCell<'static, [u8]>,
    lin_id: Cell<u8>,
    lin_len: Cell<usize>,
    lin_pos: Cell<usize>,
}

impl Usart1<'_> {
    pub const fn new() -> Self {
        Usart1 {
            regs: USART1_BASE,
            tx_client: OptionalCell::empty(),
            rx_client: OptionalCell::empty(),
            tx_buffer: TakeCell::empty(),
            tx_len: Cell::new(0),
            tx_pos: Cell::new(0),
            tx_state: Cell::new(TxState::Idle),
            fast_tx: Cell::new(false),
            rx_buffer: TakeCell::empty(),
            rx_len: Cell::new(0),
            rx_pos: Cell::new(0),
            rx_state: Cell::new(RxState::Idle),
            xdmac: OptionalCell::empty(),
            lin_state: Cell::new(LinState::Off),
            lin_client: OptionalCell::empty(),
            lin_buffer: TakeCell::empty(),
            lin_id: Cell::new(0),
            lin_len: Cell::new(0),
            lin_pos: Cell::new(0),
        }
    }

    pub fn set_xdmac(&self, xdmac: &'static Xdmac) {
        self.xdmac.set(xdmac);
    }

    pub fn handle_interrupt(&self) {
        let csr = self.regs.csr.extract();
        let imr = self.regs.imr.extract();

        if self.lin_state.get() != LinState::Off {
            self.handle_lin_interrupt(csr.get(), imr.get());
            return;
        }

        // ---- DMA RX: overrun error ------------------------------------
        // With DMA active, RXRDY is not enabled as an interrupt; the
        // XDMAC reads RHR via hardware handshake. OVRE fires if the DMA
        // can't keep up (shouldn't happen) or if CUBC reached zero and
        // bytes keep arriving.
        if csr.is_set(Csr::OVRE) && self.rx_state.get() == RxState::ReceivingDma {
            self.regs.idr.write(Ir::TIMEOUT::SET + Ir::OVRE::SET);
            self.regs.cr.write(Cr::RSTSTA::SET);
            self.regs.rtor.write(Rtor::TO.val(0));
            self.xdmac
                .map(|x| x.disable_channel(xdmac::USART1_RX_CHANNEL));
            let received = self.xdmac.map_or(0, |x| x.usart1_rx_transferred() as usize);
            if let Some(buf) = self.rx_buffer.take() {
                self.rx_state.set(RxState::Idle);
                self.rx_client.map(|c| {
                    c.received_buffer(
                        buf,
                        received,
                        Err(ErrorCode::FAIL),
                        hil::uart::Error::OverrunError,
                    )
                });
            }
            return;
        }

        // ---- DMA RX: timeout (normal completion) ----------------------
        if csr.is_set(Csr::TIMEOUT)
            && imr.is_set(Ir::TIMEOUT)
            && self.rx_state.get() == RxState::ReceivingDma
        {
            self.regs.idr.write(Ir::TIMEOUT::SET + Ir::OVRE::SET);
            self.regs.rtor.write(Rtor::TO.val(0));
            self.xdmac
                .map(|x| x.disable_channel(xdmac::USART1_RX_CHANNEL));
            let received = self.xdmac.map_or(0, |x| x.usart1_rx_transferred() as usize);
            if let Some(buf) = self.rx_buffer.take() {
                self.rx_state.set(RxState::Idle);
                self.rx_client
                    .map(|c| c.received_buffer(buf, received, Ok(()), hil::uart::Error::None));
            }
            return;
        }

        // ---- Interrupt-driven RX errors -------------------------------
        if (csr.is_set(Csr::OVRE) || csr.is_set(Csr::FRAME) || csr.is_set(Csr::PARE))
            && imr.is_set(Ir::RXRDY)
        {
            self.regs.idr.write(
                Ir::RXRDY::SET + Ir::TIMEOUT::SET + Ir::OVRE::SET + Ir::FRAME::SET + Ir::PARE::SET,
            );
            self.regs.cr.write(Cr::RSTSTA::SET);
            let error = if csr.is_set(Csr::OVRE) {
                hil::uart::Error::OverrunError
            } else if csr.is_set(Csr::FRAME) {
                hil::uart::Error::FramingError
            } else {
                hil::uart::Error::ParityError
            };
            if let Some(buf) = self.rx_buffer.take() {
                let pos = self.rx_pos.get();
                self.rx_state.set(RxState::Idle);
                self.rx_client
                    .map(|c| c.received_buffer(buf, pos, Err(ErrorCode::FAIL), error));
            }
            return;
        }

        // ---- Interrupt-driven RX timeout ------------------------------
        if csr.is_set(Csr::TIMEOUT) && imr.is_set(Ir::TIMEOUT) {
            self.regs.idr.write(Ir::RXRDY::SET + Ir::TIMEOUT::SET);
            self.regs.rtor.write(Rtor::TO.val(0));
            if let Some(buf) = self.rx_buffer.take() {
                let pos = self.rx_pos.get();
                self.rx_state.set(RxState::Idle);
                self.rx_client
                    .map(|c| c.received_buffer(buf, pos, Ok(()), hil::uart::Error::None));
            }
            return;
        }

        // ---- Interrupt-driven RX data ready ---------------------------
        if csr.is_set(Csr::RXRDY) && imr.is_set(Ir::RXRDY) {
            let byte = self.regs.rhr.read(Rhr::RXCHR) as u8;
            self.rx_buffer.map(|buf| {
                let pos = self.rx_pos.get();
                if pos < buf.len() {
                    buf[pos] = byte;
                    self.rx_pos.set(pos + 1);
                }
            });
            let pos = self.rx_pos.get();
            let len = self.rx_len.get();
            if pos >= len {
                self.regs.idr.write(Ir::RXRDY::SET + Ir::TIMEOUT::SET);
                self.regs.rtor.write(Rtor::TO.val(0));
                if let Some(buf) = self.rx_buffer.take() {
                    self.rx_state.set(RxState::Idle);
                    self.rx_client
                        .map(|c| c.received_buffer(buf, pos, Ok(()), hil::uart::Error::None));
                }
            }
        }

        // ---- TX ready (send next byte) --------------------------------
        if csr.is_set(Csr::TXRDY) && imr.is_set(Ir::TXRDY) {
            let pos = self.tx_pos.get();
            let len = self.tx_len.get();
            if pos < len {
                self.tx_buffer.map(|buf| {
                    let mut p = pos;
                    loop {
                        self.regs.thr.write(Thr::TXCHR.val(buf[p] as u32));
                        p += 1;
                        if p >= len || !self.fast_tx.get() {
                            break;
                        }
                        // At high baud rates a byte takes ~10 us, and a trip
                        // through the kernel loop per byte costs about as
                        // much: at 921600 that halved throughput. Feed the
                        // next byte as soon as the holding register frees.
                        let mut n = 0u32;
                        while !self.regs.csr.is_set(Csr::TXRDY) && n < 100_000 {
                            n += 1;
                        }
                    }
                    self.tx_pos.set(p);
                });
                if self.tx_pos.get() >= len {
                    // Last byte written; wait for shift register empty.
                    self.regs.idr.write(Ir::TXRDY::SET);
                    self.regs.ier.write(Ir::TXEMPTY::SET);
                    self.tx_state.set(TxState::WaitingEmpty);
                }
            }
        }

        // ---- TX shift register empty (done) ---------------------------
        if csr.is_set(Csr::TXEMPTY) && imr.is_set(Ir::TXEMPTY) {
            self.regs.idr.write(Ir::TXEMPTY::SET);
            if let Some(buf) = self.tx_buffer.take() {
                let len = self.tx_len.get();
                self.tx_state.set(TxState::Idle);
                self.tx_client
                    .map(|c| c.transmitted_buffer(buf, len, Ok(())));
            }
        }
    }
}

// ---------------------------------------------------------------------------
// LIN master
// ---------------------------------------------------------------------------

// Raw US_CSR / US_IER bits used by the LIN state machine.
const CSR_RXRDY: u32 = 1 << 0;
const CSR_TXRDY: u32 = 1 << 1;
const CSR_OVRE: u32 = 1 << 5;
const CSR_FRAME: u32 = 1 << 6;
const CSR_LINTC: u32 = 1 << 15;
/// LINBE, LINISFE, LINIPE, LINCE, LINSNRE, LINSTE, LINHTE: US_CSR[31:25].
const CSR_LIN_ERRORS: u32 = 0xFE00_0000;

impl<'a> Usart1<'a> {
    pub fn set_lin_client(&self, client: &'a dyn LinClient) {
        self.lin_client.set(client);
    }

    /// Switch USART1 to LIN master mode at `baud` (1-20 kbit/s; LIN uses
    /// 19200 or 9600). Fails with BUSY if a UART transfer or a LIN frame is in
    /// progress. The transceiver's EN pin is the caller's business: raise it
    /// after this, so TXD is already idling recessive.
    pub fn lin_master_enable(&self, baud: u32) -> Result<(), ErrorCode> {
        if !(1_000..=20_000).contains(&baud) {
            return Err(ErrorCode::INVAL);
        }
        match self.lin_state.get() {
            LinState::Publishing | LinState::Subscribing => return Err(ErrorCode::BUSY),
            LinState::Off | LinState::Idle => {}
        }
        if self.tx_state.get() != TxState::Idle || self.rx_state.get() != RxState::Idle {
            return Err(ErrorCode::BUSY);
        }

        self.regs.idr.set(0xFFFF_FFFF);
        self.regs
            .cr
            .write(Cr::RSTRX::SET + Cr::RSTTX::SET + Cr::RXDIS::SET + Cr::TXDIS::SET);
        self.regs.mr.write(
            Mr::USART_MODE::LinMaster
                + Mr::USCLKS::Mck
                + Mr::CHRL::Bits8
                + Mr::PAR::None
                + Mr::NBSTOP::One
                + Mr::OVER::X16,
        );
        // Same rounding as `configure`: 19200 gives CD 488, FP 2 (19201 baud).
        let eighths = (MCK_HZ + baud) / (2 * baud);
        self.regs
            .brgr
            .write(Brgr::CD.val(eighths / 8) + Brgr::FP.val(eighths % 8));
        self.regs.linmr.write(Linmr::NACT::Ignore);
        self.regs
            .cr
            .write(Cr::RSTSTA::SET + Cr::RXEN::SET + Cr::TXEN::SET);
        self.lin_state.set(LinState::Idle);
        Ok(())
    }

    /// Leave LIN mode. A frame in progress is aborted and reported.
    pub fn lin_disable(&self) {
        if self.lin_state.get() == LinState::Off {
            return;
        }
        let _ = self.lin_abort();
        self.regs.idr.set(0xFFFF_FFFF);
        self.regs
            .cr
            .write(Cr::RSTRX::SET + Cr::RSTTX::SET + Cr::RXDIS::SET + Cr::TXDIS::SET);
        self.regs.mr.write(Mr::USART_MODE::Normal);
        self.lin_state.set(LinState::Off);
    }

    /// Send a header for `id` and then the response from `buffer[..len]`.
    pub fn lin_publish(
        &self,
        id: u8,
        buffer: &'static mut [u8],
        len: usize,
        checksum: LinChecksum,
    ) -> Result<(), (ErrorCode, &'static mut [u8])> {
        self.lin_start(id, buffer, len, checksum, false)
    }

    /// Send a header for `id` and receive a `len`-byte response from a slave
    /// into `buffer`. A slave that does not answer is reported as
    /// `lin_error::NO_RESPONSE` by the hardware (LINSNRE).
    pub fn lin_subscribe(
        &self,
        id: u8,
        buffer: &'static mut [u8],
        len: usize,
        checksum: LinChecksum,
    ) -> Result<(), (ErrorCode, &'static mut [u8])> {
        self.lin_start(id, buffer, len, checksum, true)
    }

    /// Abort the frame in progress. Its client is told synchronously, with
    /// `lin_error::ABORTED`.
    pub fn lin_abort(&self) -> Result<(), ErrorCode> {
        match self.lin_state.get() {
            LinState::Publishing | LinState::Subscribing => {
                self.regs.cr.write(Cr::LINABT::SET);
                self.lin_finish(lin_error::ABORTED);
                Ok(())
            }
            LinState::Idle => Ok(()),
            LinState::Off => Err(ErrorCode::OFF),
        }
    }

    fn lin_start(
        &self,
        id: u8,
        buffer: &'static mut [u8],
        len: usize,
        checksum: LinChecksum,
        subscribe: bool,
    ) -> Result<(), (ErrorCode, &'static mut [u8])> {
        match self.lin_state.get() {
            LinState::Off => return Err((ErrorCode::OFF, buffer)),
            LinState::Publishing | LinState::Subscribing => return Err((ErrorCode::BUSY, buffer)),
            LinState::Idle => {}
        }
        if id > 0x3F {
            return Err((ErrorCode::INVAL, buffer));
        }
        if len == 0 || len > 8 || len > buffer.len() {
            return Err((ErrorCode::SIZE, buffer));
        }
        if !self.regs.csr.is_set(Csr::TXRDY) {
            // Idle, so nothing of ours is in flight: the transmitter is wedged
            // (see `lin_reset_txrx`). Recover once rather than refuse forever.
            self.lin_reset_txrx();
            if !self.regs.csr.is_set(Csr::TXRDY) {
                return Err((ErrorCode::BUSY, buffer));
            }
        }

        // Diagnostic frames (master request 0x3C, slave response 0x3D) always
        // carry the classic checksum (LIN 2.x, 2.8.3).
        let classic = checksum == LinChecksum::Classic || id == 0x3C || id == 0x3D;

        // Clear the previous frame's status, and anything echoed into RHR.
        self.regs.cr.write(Cr::RSTSTA::SET);
        let mut n = 0;
        while self.regs.csr.is_set(Csr::RXRDY) && n < 4 {
            let _ = self.regs.rhr.get();
            n += 1;
        }

        let nact = if subscribe {
            Linmr::NACT::Subscribe
        } else {
            Linmr::NACT::Publish
        };
        let chk = if classic {
            Linmr::CHKTYP::Classic
        } else {
            Linmr::CHKTYP::Enhanced
        };
        // PARDIS = 0 (hardware adds the parity bits), CHKDIS = 0, DLM = 0
        // (length from DLC), FSDIS = 0 (frame slot mode on).
        self.regs
            .linmr
            .write(nact + chk + Linmr::DLC.val(len as u32 - 1));

        self.lin_id.set(id);
        self.lin_len.set(len);
        self.lin_pos.set(0);
        self.lin_buffer.replace(buffer);
        self.lin_state.set(if subscribe {
            LinState::Subscribing
        } else {
            LinState::Publishing
        });

        // Writing LINIR starts the header: break, sync 0x55, protected ID.
        self.regs.linir.write(Linir::IDCHR.val(id as u32));

        let data_irq = if subscribe {
            CSR_RXRDY | CSR_OVRE | CSR_FRAME
        } else {
            CSR_TXRDY
        };
        self.regs.ier.set(CSR_LINTC | CSR_LIN_ERRORS | data_irq);
        Ok(())
    }

    fn handle_lin_interrupt(&self, csr: u32, imr: u32) {
        let state = self.lin_state.get();
        if state != LinState::Publishing && state != LinState::Subscribing {
            if csr & CSR_RXRDY != 0 {
                let _ = self.regs.rhr.get();
            }
            return;
        }

        let mut errors = (csr & CSR_LIN_ERRORS) >> 25;

        if state == LinState::Subscribing {
            if csr & (CSR_OVRE | CSR_FRAME) != 0 {
                errors |= lin_error::OVERRUN;
            }
            if csr & CSR_RXRDY != 0 {
                let byte = self.regs.rhr.read(Rhr::RXCHR) as u8;
                let pos = self.lin_pos.get();
                if pos < self.lin_len.get() {
                    self.lin_buffer.map(|buf| buf[pos] = byte);
                    self.lin_pos.set(pos + 1);
                }
            }
        } else {
            // Publishing. The transceiver echoes the bus back; the USART
            // checks it (LINBE) and the bytes themselves are not needed.
            if csr & CSR_RXRDY != 0 {
                let _ = self.regs.rhr.get();
            }
            if csr & CSR_TXRDY != 0 && imr & CSR_TXRDY != 0 {
                let pos = self.lin_pos.get();
                if pos < self.lin_len.get() {
                    self.lin_buffer
                        .map(|buf| self.regs.thr.write(Thr::TXCHR.val(buf[pos] as u32)));
                    self.lin_pos.set(pos + 1);
                }
                if self.lin_pos.get() >= self.lin_len.get() {
                    self.regs.idr.set(CSR_TXRDY);
                }
            }
        }

        let done = csr & CSR_LINTC != 0;
        if errors != 0 || done {
            if !done {
                self.regs.cr.write(Cr::LINABT::SET);
            }
            self.lin_finish(errors);
        }
    }

    /// Reset and re-enable the transmitter and receiver.
    ///
    /// Seen on board 000017: a subscribed frame ended in LINBE, was aborted
    /// with LINABT, and TXRDY then stayed low indefinitely (TXEMPTY high), so
    /// no further header could be started. A TX/RX reset clears it. The reset
    /// and the enable must be separate writes: written together, the
    /// transmitter is left disabled (TXEMPTY drops too).
    fn lin_reset_txrx(&self) {
        self.regs
            .cr
            .write(Cr::RSTRX::SET + Cr::RSTTX::SET + Cr::RSTSTA::SET);
        self.regs.cr.write(Cr::RXEN::SET + Cr::TXEN::SET);
    }

    fn lin_finish(&self, mut errors: u32) {
        self.regs.idr.set(0xFFFF_FFFF);
        if errors != 0 {
            // Any error or abort can leave the LIN state machine mid-frame.
            self.lin_reset_txrx();
        } else {
            self.regs.cr.write(Cr::RSTSTA::SET);
        }
        let state = self.lin_state.get();
        self.lin_state.set(LinState::Idle);

        let pos = self.lin_pos.get();
        let len = self.lin_len.get();
        let count = if state == LinState::Subscribing {
            if errors == 0 && pos < len {
                errors |= lin_error::SHORT;
            }
            pos
        } else if errors == 0 {
            len
        } else {
            pos
        };
        let id = self.lin_id.get();
        if let Some(buf) = self.lin_buffer.take() {
            self.lin_client
                .map(|c| c.frame_done(id, buf, count, errors));
        }
    }
}

// ---------------------------------------------------------------------------
// HIL: Configure
// ---------------------------------------------------------------------------

impl hil::uart::Configure for Usart1<'_> {
    fn configure(&self, params: hil::uart::Parameters) -> Result<(), ErrorCode> {
        if self.lin_state.get() != LinState::Off {
            return Err(ErrorCode::BUSY);
        }
        // Reset and disable TX/RX.
        self.regs
            .cr
            .write(Cr::RSTRX::SET + Cr::RSTTX::SET + Cr::RXDIS::SET + Cr::TXDIS::SET);

        // Mode: normal USART, MCK clock, 8-bit, selected parity, stop bits, 16× oversampling.
        let par = match params.parity {
            hil::uart::Parity::None => Mr::PAR::None,
            hil::uart::Parity::Even => Mr::PAR::Even,
            hil::uart::Parity::Odd => Mr::PAR::Odd,
        };
        let stop = match params.stop_bits {
            hil::uart::StopBits::One => Mr::NBSTOP::One,
            hil::uart::StopBits::Two => Mr::NBSTOP::Two,
        };
        self.regs
            .mr
            .write(Mr::USCLKS::Mck + Mr::CHRL::Bits8 + par + stop + Mr::OVER::X16);

        // Baud rate generator: MCK / (16 × (CD + FP/8)), rounded to the
        // nearest eighth. The fractional part matters at high rates: 921600
        // with CD alone comes out at 937500 (1.7% off, marginal for a UART);
        // with FP it is 925926 (0.5%). It also brings 115200 to within 0.01%.
        let eighths = (MCK_HZ + params.baud_rate) / (2 * params.baud_rate);
        self.fast_tx.set(params.baud_rate >= 460_800);
        self.regs
            .brgr
            .write(Brgr::CD.val(eighths / 8) + Brgr::FP.val(eighths % 8));

        // Clear status flags and enable TX + RX.
        self.regs
            .cr
            .write(Cr::RSTSTA::SET + Cr::RXEN::SET + Cr::TXEN::SET);

        Ok(())
    }
}

// ---------------------------------------------------------------------------
// HIL: Transmit
// ---------------------------------------------------------------------------

impl<'a> hil::uart::Transmit<'a> for Usart1<'a> {
    fn set_transmit_client(&self, client: &'a dyn hil::uart::TransmitClient) {
        self.tx_client.set(client);
    }

    fn transmit_buffer(
        &self,
        tx_buffer: &'static mut [u8],
        tx_len: usize,
    ) -> Result<(), (ErrorCode, &'static mut [u8])> {
        if self.tx_state.get() != TxState::Idle || self.lin_state.get() != LinState::Off {
            return Err((ErrorCode::BUSY, tx_buffer));
        }
        if tx_len == 0 || tx_len > tx_buffer.len() {
            return Err((ErrorCode::SIZE, tx_buffer));
        }
        self.tx_len.set(tx_len);
        self.tx_pos.set(0);
        self.tx_state.set(TxState::Sending);
        self.tx_buffer.replace(tx_buffer);
        // Enable TXRDY interrupt; first byte goes in handle_interrupt.
        self.regs.ier.write(Ir::TXRDY::SET);
        Ok(())
    }

    fn transmit_word(&self, _word: u32) -> Result<(), ErrorCode> {
        Err(ErrorCode::FAIL)
    }

    fn transmit_abort(&self) -> Result<(), ErrorCode> {
        if self.tx_state.get() == TxState::Idle {
            return Ok(());
        }
        self.regs.idr.write(Ir::TXRDY::SET + Ir::TXEMPTY::SET);
        self.tx_state.set(TxState::Idle);
        if let Some(buf) = self.tx_buffer.take() {
            let len = self.tx_pos.get();
            self.tx_client
                .map(|c| c.transmitted_buffer(buf, len, Err(ErrorCode::CANCEL)));
        }
        Err(ErrorCode::BUSY)
    }
}

// ---------------------------------------------------------------------------
// HIL: Receive
// ---------------------------------------------------------------------------

impl<'a> hil::uart::Receive<'a> for Usart1<'a> {
    fn set_receive_client(&self, client: &'a dyn hil::uart::ReceiveClient) {
        self.rx_client.set(client);
    }

    fn receive_buffer(
        &self,
        rx_buffer: &'static mut [u8],
        rx_len: usize,
    ) -> Result<(), (ErrorCode, &'static mut [u8])> {
        if self.rx_state.get() != RxState::Idle || self.lin_state.get() != LinState::Off {
            return Err((ErrorCode::BUSY, rx_buffer));
        }
        if rx_len == 0 || rx_len > rx_buffer.len() {
            return Err((ErrorCode::SIZE, rx_buffer));
        }
        self.rx_len.set(rx_len);
        self.rx_pos.set(0);
        self.rx_state.set(RxState::Receiving);
        self.rx_buffer.replace(rx_buffer);
        self.regs
            .ier
            .write(Ir::RXRDY::SET + Ir::OVRE::SET + Ir::FRAME::SET + Ir::PARE::SET);
        Ok(())
    }

    fn receive_word(&self) -> Result<(), ErrorCode> {
        Err(ErrorCode::FAIL)
    }

    fn receive_abort(&self) -> Result<(), ErrorCode> {
        let state = self.rx_state.get();
        if state == RxState::Idle {
            return Ok(());
        }
        if state == RxState::ReceivingDma {
            self.xdmac
                .map(|x| x.disable_channel(xdmac::USART1_RX_CHANNEL));
            self.regs.idr.write(Ir::TIMEOUT::SET + Ir::OVRE::SET);
            let received = self.xdmac.map_or(0, |x| x.usart1_rx_transferred() as usize);
            self.regs.rtor.write(Rtor::TO.val(0));
            self.rx_state.set(RxState::Idle);
            if let Some(buf) = self.rx_buffer.take() {
                self.rx_client.map(|c| {
                    c.received_buffer(
                        buf,
                        received,
                        Err(ErrorCode::CANCEL),
                        hil::uart::Error::Aborted,
                    )
                });
            }
        } else {
            self.regs.idr.write(
                Ir::RXRDY::SET + Ir::TIMEOUT::SET + Ir::OVRE::SET + Ir::FRAME::SET + Ir::PARE::SET,
            );
            self.regs.rtor.write(Rtor::TO.val(0));
            self.rx_state.set(RxState::Idle);
            if let Some(buf) = self.rx_buffer.take() {
                let pos = self.rx_pos.get();
                self.rx_client.map(|c| {
                    c.received_buffer(buf, pos, Err(ErrorCode::CANCEL), hil::uart::Error::Aborted)
                });
            }
        }
        Err(ErrorCode::BUSY)
    }
}

// ---------------------------------------------------------------------------
// HIL: ReceiveAdvanced (interbyte timeout via US_RTOR)
// ---------------------------------------------------------------------------

impl<'a> hil::uart::ReceiveAdvanced<'a> for Usart1<'a> {
    fn receive_automatic(
        &self,
        rx_buffer: &'static mut [u8],
        rx_len: usize,
        interbyte_timeout: u8,
    ) -> Result<(), (ErrorCode, &'static mut [u8])> {
        if self.rx_state.get() != RxState::Idle || self.lin_state.get() != LinState::Off {
            return Err((ErrorCode::BUSY, rx_buffer));
        }
        if rx_len == 0 || rx_len > rx_buffer.len() {
            return Err((ErrorCode::SIZE, rx_buffer));
        }
        self.rx_len.set(rx_len);
        self.rx_pos.set(0);

        // Use DMA receive when XDMAC is available. The XDMAC reads
        // bytes from USART1 RHR directly into the buffer via hardware
        // handshake, eliminating per-byte CPU interrupts. The USART
        // RTOR timeout still fires after the last byte, at which point
        // we stop the DMA and deliver the buffer.
        if let Some(xdmac) = self.xdmac.get() {
            let dst_addr = rx_buffer.as_ptr() as u32;
            self.rx_state.set(RxState::ReceivingDma);
            self.rx_buffer.replace(rx_buffer);

            xdmac.configure_periph_to_mem(
                xdmac::USART1_RX_CHANNEL,
                xdmac::USART1_RX_PERID,
                USART1_RHR_ADDR,
                dst_addr,
                rx_len as u32,
            );
            xdmac.enable_channel(xdmac::USART1_RX_CHANNEL);

            let to = interbyte_timeout as u32 * RTOR_MULTIPLIER;
            self.regs.rtor.write(Rtor::TO.val(to));
            self.regs.cr.write(Cr::STTTO::SET);
            self.regs.ier.write(Ir::TIMEOUT::SET + Ir::OVRE::SET);
        } else {
            self.rx_state.set(RxState::Receiving);
            self.rx_buffer.replace(rx_buffer);
            self.regs.rtor.write(Rtor::TO.val(interbyte_timeout as u32));
            self.regs.cr.write(Cr::STTTO::SET);
            self.regs.ier.write(
                Ir::RXRDY::SET + Ir::TIMEOUT::SET + Ir::OVRE::SET + Ir::FRAME::SET + Ir::PARE::SET,
            );
        }
        Ok(())
    }
}

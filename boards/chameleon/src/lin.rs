// Licensed under the Apache License, Version 2.0 or the MIT License.
// SPDX-License-Identifier: Apache-2.0 OR MIT
// Copyright Tock Contributors 2026.

//! LIN A master, for userspace.
//!
//! USART1 in LIN master mode drives U6 (NCV7321) onto J1 pin 21 (`LIN0`).
//! With EN high the transceiver is in normal mode and its INH output powers
//! the master pull-up (D6, R18 1k), so this node is the bus master and the
//! other end needs no termination of its own.
//!
//! One process owns the bus: the first to enable it, until it disables it.
//!
//! # Syscalls
//!
//! Command:
//!   0. Driver present.
//!   1. Enable at `arg1` baud (1000-20000; LIN uses 19200 or 9600). Raises EN.
//!   2. Publish: header for `arg1` (0-0x3F), then the response from read-only
//!      allow 0. `arg2` = length (1-8) | classic checksum << 8.
//!   3. Subscribe: header for `arg1`, response of `arg2` bytes into read-write
//!      allow 0. `arg2` as for publish.
//!   4. Disable. Lowers EN, which takes the transceiver and the master
//!      pull-up off the bus.
//!   5. Abort the frame in progress.
//!
//! Subscribe 0: frame done, `(errors, id, length)`. `errors` is 0 on success,
//! else the `samv71q21b::uart::lin_error` bits. For a subscribed frame,
//! `length` is the number of response bytes received.

use core::cell::Cell;

use kernel::grant::{AllowRoCount, AllowRwCount, Grant, UpcallCount};
use kernel::processbuffer::{ReadableProcessBuffer, WriteableProcessBuffer};
use kernel::syscall::{CommandReturn, SyscallDriver};
use kernel::utilities::cells::{OptionalCell, TakeCell};
use kernel::{ErrorCode, ProcessId};

use samv71q21b::gpio::GPIOPin;
use samv71q21b::uart::{LinChecksum, LinClient, Usart1};

/// Vendor-specific driver number, after `bl_reboot`'s 0x9_0001.
pub const DRIVER_NUM: usize = 0x9_0002;

mod upcall {
    pub const FRAME_DONE: usize = 0;
    pub const COUNT: u8 = 1;
}
mod ro_allow {
    pub const TX: usize = 0;
    pub const COUNT: u8 = 1;
}
mod rw_allow {
    pub const RX: usize = 0;
    pub const COUNT: u8 = 1;
}

#[derive(Default)]
pub struct App;

pub type LinGrant = Grant<
    App,
    UpcallCount<{ upcall::COUNT }>,
    AllowRoCount<{ ro_allow::COUNT }>,
    AllowRwCount<{ rw_allow::COUNT }>,
>;

pub struct LinDriver<'a> {
    usart: &'a Usart1<'a>,
    /// U6 EN (PA22).
    en: &'a GPIOPin<'a>,
    apps: LinGrant,
    buffer: TakeCell<'static, [u8]>,
    /// The process that enabled the bus.
    owner: OptionalCell<ProcessId>,
    /// Whether the frame in flight is a subscribe.
    subscribing: Cell<bool>,
}

impl<'a> LinDriver<'a> {
    pub fn new(
        usart: &'a Usart1<'a>,
        en: &'a GPIOPin<'a>,
        apps: LinGrant,
        buffer: &'static mut [u8; 8],
    ) -> Self {
        LinDriver {
            usart,
            en,
            apps,
            buffer: TakeCell::new(buffer),
            owner: OptionalCell::empty(),
            subscribing: Cell::new(false),
        }
    }

    fn frame_args(id: usize, arg2: usize) -> Result<(u8, usize, LinChecksum), ErrorCode> {
        let len = arg2 & 0xFF;
        if id > 0x3F {
            return Err(ErrorCode::INVAL);
        }
        if len == 0 || len > 8 {
            return Err(ErrorCode::SIZE);
        }
        let checksum = if arg2 & 0x100 != 0 {
            LinChecksum::Classic
        } else {
            LinChecksum::Enhanced
        };
        Ok((id as u8, len, checksum))
    }

    fn publish(&self, processid: ProcessId, id: usize, arg2: usize) -> Result<(), ErrorCode> {
        let (id, len, checksum) = Self::frame_args(id, arg2)?;
        let buf = self.buffer.take().ok_or(ErrorCode::BUSY)?;
        let copied = self
            .apps
            .enter(processid, |_, kernel_data| {
                kernel_data
                    .get_readonly_processbuffer(ro_allow::TX)
                    .and_then(|tx| {
                        tx.enter(|data| {
                            if data.len() < len {
                                return false;
                            }
                            for (d, s) in buf[..len].iter_mut().zip(data.iter()) {
                                *d = s.get();
                            }
                            true
                        })
                    })
                    .unwrap_or(false)
            })
            .unwrap_or(false);
        if !copied {
            self.buffer.replace(buf);
            return Err(ErrorCode::SIZE);
        }
        self.subscribing.set(false);
        self.usart
            .lin_publish(id, buf, len, checksum)
            .map_err(|(e, buf)| {
                self.buffer.replace(buf);
                e
            })
    }

    fn subscribe(&self, id: usize, arg2: usize) -> Result<(), ErrorCode> {
        let (id, len, checksum) = Self::frame_args(id, arg2)?;
        let buf = self.buffer.take().ok_or(ErrorCode::BUSY)?;
        self.subscribing.set(true);
        self.usart
            .lin_subscribe(id, buf, len, checksum)
            .map_err(|(e, buf)| {
                self.buffer.replace(buf);
                e
            })
    }
}

impl LinClient for LinDriver<'_> {
    fn frame_done(&self, id: u8, buffer: &'static mut [u8], len: usize, errors: u32) {
        let subscribing = self.subscribing.get();
        self.owner.map(|processid| {
            let _ = self.apps.enter(processid, |_, kernel_data| {
                let mut count = len;
                if subscribing {
                    count = kernel_data
                        .get_readwrite_processbuffer(rw_allow::RX)
                        .and_then(|rx| {
                            rx.mut_enter(|data| {
                                let n = len.min(data.len());
                                for (d, s) in data.iter().zip(buffer[..n].iter()) {
                                    d.set(*s);
                                }
                                n
                            })
                        })
                        .unwrap_or(0);
                }
                let _ = kernel_data
                    .schedule_upcall(upcall::FRAME_DONE, (errors as usize, id as usize, count));
            });
        });
        self.buffer.replace(buffer);
    }
}

impl SyscallDriver for LinDriver<'_> {
    fn command(
        &self,
        command_num: usize,
        arg1: usize,
        arg2: usize,
        processid: ProcessId,
    ) -> CommandReturn {
        if command_num == 0 {
            return CommandReturn::success();
        }

        // Everything else is for the owner, or for the first to enable.
        let owned_by_caller = self.owner.map_or(false, |o| o == processid);
        if !owned_by_caller {
            let free = self.owner.map_or(true, |o| {
                // An owner that has died or restarted gives the bus up.
                self.apps.enter(o, |_, _| ()).is_err()
            });
            if !(command_num == 1 && free) {
                return CommandReturn::failure(if free {
                    ErrorCode::OFF
                } else {
                    ErrorCode::RESERVE
                });
            }
        }

        let result = match command_num {
            1 => match self.usart.lin_master_enable(arg1 as u32) {
                Ok(()) => {
                    // TXD idles recessive by now; bring the transceiver up.
                    self.en.set();
                    self.owner.set(processid);
                    Ok(())
                }
                Err(e) => Err(e),
            },
            2 => self.publish(processid, arg1, arg2),
            3 => self.subscribe(arg1, arg2),
            4 => {
                self.en.clear();
                self.usart.lin_disable();
                self.owner.clear();
                Ok(())
            }
            5 => self.usart.lin_abort(),
            _ => Err(ErrorCode::NOSUPPORT),
        };
        match result {
            Ok(()) => CommandReturn::success(),
            Err(e) => CommandReturn::failure(e),
        }
    }

    fn allocate_grant(&self, processid: ProcessId) -> Result<(), kernel::process::Error> {
        self.apps.enter(processid, |_, _| {})
    }
}

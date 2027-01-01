//! The USB controller, which the RP2040 has too.

pub use picoem_common::usb::*;

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Bus;
    use picoem_common::ClockTree;
    use crate::bus::RESET_USBCTRL;
    use crate::irq::IRQ_USBCTRL_IRQ;

    const RESETS_BASE: u32 = 0x4002_0000;
    const RESETS_CLR: u32 = RESETS_BASE + 0x3000;

    fn release_usbctrl(bus: &mut Bus) {
        // USBCTRL is held in reset post-bootrom; firmware must release
        // it before any register read returns non-zero. Mirrors the
        // `runtime_init_bootrom_reset` step pico-sdk emits.
        bus.write32(RESETS_CLR, 1 << RESET_USBCTRL, 0);
    }

    // --- Module-level (no Bus) -------------------------------------------

    #[test]
    fn default_reads_static_no_device() {
        let mut u = UsbCtrl::new(IRQ_USBCTRL_IRQ);
        assert_eq!(
            u.read32(SIE_STATUS),
            0,
            "VBUS_DETECTED, CONNECTED, etc all 0"
        );
        assert_eq!(u.read32(BUFF_STATUS), 0);
        assert_eq!(u.read32(INTS), 0);
        assert_eq!(u.read32(INTR), 0);
    }

    #[test]
    fn pico_sdk_init_sequence_no_fault() {
        let mut u = UsbCtrl::new(IRQ_USBCTRL_IRQ);
        let mut irqs = 0u64;
        // Slim transcription of pico-sdk's `usb_device_init`: program
        // USB_MUXING + USB_PWR, set MAIN_CTRL.CONTROLLER_EN, then
        // SIE_CTRL with PULLUP_EN. Read SIE_STATUS — must report no
        // VBUS, no IRQ.
        u.write32(USB_MUXING, 0x00000009, 0, &mut irqs); // TO_PHY | SOFTCON
        u.write32(USB_PWR, 0x000000A0, 0, &mut irqs); // VBUS_DETECT_OVERRIDE_EN | VBUS_EN_OVERRIDE_EN
        u.write32(MAIN_CTRL, 0x00000001, 0, &mut irqs); // CONTROLLER_EN
        u.write32(SIE_CTRL, 0x00010000, 0, &mut irqs); // PULLUP_EN
        let status = u.read32(SIE_STATUS);
        assert_eq!(status & (1 << 17), 0, "VBUS_DETECTED clear");
        assert_eq!(status & (1 << 16), 0, "CONNECTED clear");
        assert_eq!(status, 0, "every status bit must read 0 on stub");
        assert_eq!(irqs, 0, "init sequence raises no NVIC bit");
    }

    #[test]
    fn sie_status_writes_drop_silently_reads_return_zero() {
        let mut u = UsbCtrl::new(IRQ_USBCTRL_IRQ);
        let mut irqs = 0u64;
        // The HLD-cited W1C bits (V5 §Component 1): {SUSPENDED=4,
        // RESUME=11, VBUS_DETECTED=17, TRANS_COMPLETE=18, BUS_RESET=19}.
        // For each, writing `1` must leave the register at 0.
        for bit in [4, 11, 17, 18, 19] {
            u.write32(SIE_STATUS, 1u32 << bit, 0, &mut irqs);
            let status = u.read32(SIE_STATUS);
            assert_eq!(
                status & (1u32 << bit),
                0,
                "SIE_STATUS bit {bit} must read 0 after write",
            );
        }
        // A write with all-ones still reads 0 (writes drop silently).
        u.write32(SIE_STATUS, 0xFFFF_FFFF, 0, &mut irqs);
        assert_eq!(u.read32(SIE_STATUS), 0);
        assert_eq!(irqs, 0);
    }

    #[test]
    fn plain_storage_registers_round_trip() {
        let mut u = UsbCtrl::new(IRQ_USBCTRL_IRQ);
        let mut irqs = 0u64;
        u.write32(MAIN_CTRL, 0x0000_0001, 0, &mut irqs);
        u.write32(SIE_CTRL, 0x4000_0000, 0, &mut irqs);
        u.write32(USB_MUXING, 0xDEAD_BEEF, 0, &mut irqs);
        assert_eq!(u.read32(MAIN_CTRL), 0x0000_0001);
        assert_eq!(u.read32(SIE_CTRL), 0x4000_0000);
        assert_eq!(u.read32(USB_MUXING), 0xDEAD_BEEF);
    }

    #[test]
    fn alias_bitset_works_on_main_ctrl() {
        let mut u = UsbCtrl::new(IRQ_USBCTRL_IRQ);
        let mut irqs = 0u64;
        u.write32(MAIN_CTRL, 0x1, 2 /* BITSET */, &mut irqs);
        u.write32(MAIN_CTRL, 0x4, 2, &mut irqs);
        assert_eq!(u.read32(MAIN_CTRL), 0x5);
        u.write32(MAIN_CTRL, 0x4, 3 /* BITCLR */, &mut irqs);
        assert_eq!(u.read32(MAIN_CTRL), 0x1);
    }

    #[test]
    fn dpram_word_byte_halfword_round_trip() {
        let mut u = UsbCtrl::new(IRQ_USBCTRL_IRQ);
        // Word-write at the data region (>= 0x180), then byte/halfword
        // reads should pull the right lanes.
        u.write_dpram(0x200, 0xDEAD_BEEF, 4);
        assert_eq!(u.read_dpram(0x200, 4), 0xDEAD_BEEF);
        assert_eq!(u.read_dpram(0x200, 1), 0xEF);
        assert_eq!(u.read_dpram(0x201, 1), 0xBE);
        assert_eq!(u.read_dpram(0x202, 2), 0xDEAD);

        // Byte writes at scattered offsets, then word read merges them.
        u.write_dpram(0x300, 0x11, 1);
        u.write_dpram(0x301, 0x22, 1);
        u.write_dpram(0x302, 0x33, 1);
        u.write_dpram(0x303, 0x44, 1);
        assert_eq!(u.read_dpram(0x300, 4), 0x4433_2211);

        // Halfword write at 0x400.
        u.write_dpram(0x400, 0xCAFE, 2);
        assert_eq!(u.read_dpram(0x400, 2), 0xCAFE);
        assert_eq!(u.read_dpram(0x400, 1), 0xFE);
        assert_eq!(u.read_dpram(0x401, 1), 0xCA);
    }

    #[test]
    fn reset_clears_buffer_control_region_only() {
        let mut u = UsbCtrl::new(IRQ_USBCTRL_IRQ);
        // Fill all DPRAM with 0xAA via byte writes.
        for off in 0..USBCTRL_DPRAM_SIZE {
            u.write_dpram(off, 0xAA, 1);
        }
        // Sanity: filled.
        assert_eq!(u.read_dpram(0x000, 1), 0xAA);
        assert_eq!(u.read_dpram(0x180, 1), 0xAA);
        assert_eq!(u.read_dpram(0xFFF, 1), 0xAA);

        // Set a control register so we can prove reset clears it too.
        let mut irqs = 0u64;
        u.write32(MAIN_CTRL, 0x1, 0, &mut irqs);
        assert_eq!(u.read32(MAIN_CTRL), 0x1);

        u.reset();

        // Buffer-control window cleared.
        for off in 0..DPRAM_BUFFER_CONTROL_END {
            assert_eq!(
                u.read_dpram(off, 1),
                0,
                "DPRAM[{off:#X}] must be 0 after reset",
            );
        }
        // Data region preserved.
        for off in DPRAM_BUFFER_CONTROL_END..USBCTRL_DPRAM_SIZE {
            assert_eq!(
                u.read_dpram(off, 1),
                0xAA,
                "DPRAM[{off:#X}] must be 0xAA after reset (data region)",
            );
        }
        // Registers cleared.
        assert_eq!(u.read32(MAIN_CTRL), 0);
    }

    // --- With something at the other end ----------------------------------

    use std::collections::VecDeque;
    use std::sync::{Arc, Mutex};

    const US: u32 = 150;

    fn run(u: &mut UsbCtrl, us: u32) -> bool {
        let tree = ClockTree {
            sys_clk_hz: US * 1_000_000,
            ..ClockTree::default()
        };
        let mut irqs = 0;
        for _ in 0..us {
            u.tick(US, &tree, &mut irqs);
        }
        irqs == 1 << IRQ_USBCTRL_IRQ
    }

    fn write(u: &mut UsbCtrl, offset: u32, value: u32) {
        u.write32(offset, value, 0, &mut 0);
    }

    /// Has ten bytes and then nothing; low speed.
    #[derive(Default)]
    struct TenBytes {
        given: usize,
        data1: bool,
    }

    impl UsbDevice for TenBytes {
        fn is_low_speed(&self) -> bool {
            true
        }
        fn reset(&mut self) {
            self.given = 0;
        }
        fn setup(&mut self, address: u8, _: u8, request: [u8; 8]) -> UsbReply {
            if address == 3 && request == *b"requests" {
                UsbReply::Ack
            } else {
                UsbReply::Nothing
            }
        }
        fn output(&mut self, _: u8, _: u8, _: bool, _: &[u8]) -> UsbReply {
            UsbReply::Stall
        }
        fn input(&mut self, _: u8, _: u8) -> UsbReply {
            if self.given == 10 {
                return UsbReply::Nak;
            }
            let end = (self.given + 8).min(10);
            UsbReply::Data(self.data1, (self.given as u8..end as u8).collect())
        }
        fn taken(&mut self, _: u8) {
            self.given = (self.given + 8).min(10);
            self.data1 = !self.data1;
        }
    }

    fn host_with_ten_bytes() -> UsbCtrl {
        let mut u = UsbCtrl::new(IRQ_USBCTRL_IRQ);
        u.plug(Some(UsbPlug::Device(Box::new(TenBytes::default()))));
        write(&mut u, MAIN_CTRL, CONTROLLER_EN | HOST_NDEVICE);
        assert_eq!(u.read32(INTR), 1, "HOST_CONN_DIS");
        assert_eq!(u.read32(SIE_STATUS), 1 << 8, "a low-speed device");
        write(&mut u, SIE_STATUS, SPEED);
        assert_eq!(u.read32(INTR), 0);
        write(&mut u, SIE_CTRL, KEEP_ALIVE_EN);
        write(&mut u, ADDR_ENDP, 3);
        u
    }

    #[test]
    fn host_setup_and_double_buffered_in() {
        let mut u = host_with_ten_bytes();
        write(&mut u, INTE, 1 << 3 | 1 << 4 | 1 << 10);
        u.dpram[..8].copy_from_slice(b"requests");
        write(&mut u, SIE_CTRL, KEEP_ALIVE_EN | SEND_SETUP | START_TRANS);
        assert!(run(&mut u, 100));
        assert_ne!(u.read32(SIE_STATUS) & TRANS_COMPLETE, 0);
        write(&mut u, SIE_STATUS, 0xFFFF_FFFF);

        let of = |pid: u16, last: u16| AVAILABLE | 8 | pid | last;
        u.write_dpram(0x100, EP_ENABLE | EP_DOUBLE | EP_INT_PER_BUFFER | 0x180, 4);
        let both = u32::from(of(0, 0) | SEL) | u32::from(of(DATA1, LAST)) << 16;
        u.write_dpram(0x80, both, 4);
        write(&mut u, SIE_CTRL, KEEP_ALIVE_EN | RECEIVE_DATA | START_TRANS);
        run(&mut u, 100);
        // Both are done; the second shows when the first has been seen
        for which in 0..2 {
            assert_eq!(u.read32(BUFF_STATUS), 1);
            assert_eq!(u.read32(BUFF_CPU_SHOULD_HANDLE), which);
            write(&mut u, BUFF_STATUS, 1);
        }
        assert_eq!(u.read32(BUFF_STATUS), 0);
        assert_eq!(u.read_dpram(0x80, 2) as u16, FULL | 8);
        assert_eq!(u.read_dpram(0x82, 2) as u16, FULL | LAST | DATA1 | 2);
        assert_eq!(u.dpram[0x180..0x188], [0, 1, 2, 3, 4, 5, 6, 7]);
        assert_eq!(u.dpram[0x1C0..0x1C2], [8, 9]);
        assert_ne!(u.read32(SIE_STATUS) & TRANS_COMPLETE, 0);

        // A stall ends the transfer
        write(&mut u, SIE_STATUS, 0xFFFF_FFFF);
        u.write_dpram(0x80, u32::from(of(0, LAST) | FULL | SEL), 4);
        write(&mut u, SIE_CTRL, KEEP_ALIVE_EN | SEND_DATA | START_TRANS);
        assert!(run(&mut u, 100));
        assert_ne!(u.read32(SIE_STATUS) & STALL_REC, 0);
        assert!(!u.running);
    }

    /// As TinyUSB 0.18 does it: an interrupt for the two buffers.
    #[test]
    fn host_interrupt_per_two_buffers() {
        let mut u = host_with_ten_bytes();
        u.write_dpram(0x100, EP_ENABLE | EP_DOUBLE | EP_INT_PER_PAIR | 0x180, 4);
        let of = |len: u16, more: u16| u32::from(AVAILABLE | len | more);
        u.write_dpram(0x80, of(8, SEL) | of(2, DATA1 | LAST) << 16, 4);
        write(&mut u, SIE_CTRL, KEEP_ALIVE_EN | RECEIVE_DATA | START_TRANS);
        run(&mut u, 25);
        assert_eq!(u.read_dpram(0x80, 2) as u16, FULL | 8);
        assert_eq!(u.read32(BUFF_STATUS), 0, "one of the two");
        run(&mut u, 100);
        assert_eq!(u.read32(BUFF_STATUS), 1);
        write(&mut u, BUFF_STATUS, 1);
        assert_eq!(u.read32(BUFF_STATUS), 0);
        assert_eq!(u.read32(SIE_STATUS) & RX_SHORT_PACKET, 0);
    }

    #[test]
    fn a_short_packet_ends_the_hosts_transfer() {
        for int in [EP_INT_PER_BUFFER, EP_INT_PER_PAIR] {
            let mut u = host_with_ten_bytes();
            write(&mut u, INTE, 1 << 20);
            u.write_dpram(0x100, EP_ENABLE | EP_DOUBLE | int | 0x180, 4);
            let of = |more: u16| u32::from(AVAILABLE | 64 | more);
            u.write_dpram(0x80, of(SEL) | of(DATA1 | LAST) << 16, 4);
            write(&mut u, SIE_CTRL, KEEP_ALIVE_EN | RECEIVE_DATA | START_TRANS);
            assert!(run(&mut u, 200));
            assert!(!u.running);
            assert_eq!(u.read32(BUFF_STATUS), 1);
            assert_eq!(u.read32(BUFF_CPU_SHOULD_HANDLE), 0);
            assert_eq!(u.read_dpram(0x80, 2) as u16, FULL | 8);
            assert_eq!(u.read_dpram(0x82, 2) as u16, AVAILABLE | 64 | DATA1 | LAST);
            let status = u.read32(SIE_STATUS);
            assert_eq!(status & (RX_SHORT_PACKET | NAK_REC), RX_SHORT_PACKET);
            assert_eq!(status & TRANS_COMPLETE, 0, "for LAST and for no data only");
        }
    }

    #[test]
    fn host_sees_one_device_go_before_the_next_comes() {
        let mut u = host_with_ten_bytes();
        u.plug(Some(UsbPlug::Device(Box::new(TenBytes::default()))));
        assert_eq!(u.read32(INTR) & 1, 1);
        assert_eq!(u.read32(SIE_STATUS) & SPEED, 0);
        write(&mut u, SIE_STATUS, SPEED);
        run(&mut u, 149_000);
        assert_eq!(u.read32(INTR) & 1, 0);
        run(&mut u, 2000);
        assert_eq!(u.read32(INTR) & 1, 1);
        assert_eq!(u.read32(SIE_STATUS) & SPEED, 1 << 8);
    }

    #[test]
    fn host_polls_interrupt_endpoints_by_itself() {
        let mut u = host_with_ten_bytes();
        // Every fourth frame, endpoint 1 of device 3
        u.write_dpram(8, EP_ENABLE | EP_INT_PER_BUFFER | 3 << 16 | 0x200, 4);
        write(&mut u, 4, 1 << 16 | 3);
        u.write_dpram(0x88, u32::from(AVAILABLE | LAST | SEL | DATA1 | 8), 4);
        run(&mut u, 5000);
        assert_eq!(u.read32(BUFF_STATUS), 0, "it is not on");
        write(&mut u, INT_EP_CTRL, 2);
        run(&mut u, 5000);
        assert_eq!(u.read32(BUFF_STATUS), 0, "DATA0 is not what it waits for");
        assert_ne!(u.read32(SIE_STATUS) & DATA_SEQ_ERROR, 0);
        u.write_dpram(0x88, u32::from(AVAILABLE | LAST | SEL | 8), 4);
        run(&mut u, 5000);
        assert_eq!(u.read32(BUFF_STATUS), 4);
        assert_eq!(u.dpram[0x200..0x208], [0, 1, 2, 3, 4, 5, 6, 7]);
        // The device goes
        write(&mut u, SIE_STATUS, 0xFFFF_FFFF);
        u.plug(None);
        assert_eq!(u.read32(INTR) & 1, 1);
        assert_eq!(u.read32(SIE_STATUS) & SPEED, 0);
    }

    #[test]
    fn host_stops_on_nak_if_told_to() {
        let mut u = host_with_ten_bytes();
        u.write_dpram(0x100, EP_ENABLE | EP_INT_PER_BUFFER | 0x180, 4);
        for pid in [0, DATA1, 0] {
            u.write_dpram(0x80, u32::from(AVAILABLE | LAST | SEL | pid | 8), 4);
            write(&mut u, SIE_CTRL, RECEIVE_DATA | START_TRANS);
            run(&mut u, 100);
        }
        assert!(u.running, "the device has nothing more: tried again");
        write(&mut u, NAK_POLL, STOP_EPX_ON_NAK);
        run(&mut u, 100);
        assert!(!u.running);
        assert_eq!(u.read32(INTR) >> 23 & 1, 1);
        u.write32(NAK_POLL, EPX_STOPPED_ON_NAK, 3, &mut 0);
        assert_eq!(u.read32(INTR) >> 23 & 1, 0);
    }

    #[derive(Default)]
    struct Script {
        packets: VecDeque<UsbPacket>,
        replies: Vec<UsbReply>,
        there: Vec<bool>,
    }

    struct Scripted(Arc<Mutex<Script>>);

    impl UsbHost for Scripted {
        fn attached(&mut self, there: bool) {
            self.0.lock().unwrap().there.push(there);
        }
        fn next(&mut self) -> UsbPacket {
            let next = self.0.lock().unwrap().packets.pop_front();
            next.unwrap_or(UsbPacket::Wait(100))
        }
        fn reply(&mut self, reply: UsbReply) {
            self.0.lock().unwrap().replies.push(reply);
        }
    }

    #[test]
    fn device_answers_the_host() {
        let script = Arc::new(Mutex::new(Script::default()));
        let mut u = UsbCtrl::new(IRQ_USBCTRL_IRQ);
        u.plug(Some(UsbPlug::Host(Box::new(Scripted(script.clone())))));
        write(&mut u, MAIN_CTRL, CONTROLLER_EN);
        write(&mut u, SIE_CTRL, EP_INT_PER_BUFFER);
        assert!(script.lock().unwrap().there.is_empty(), "no pull-up yet");
        write(&mut u, SIE_CTRL, EP_INT_PER_BUFFER | PULLUP_EN);
        assert_eq!(script.lock().unwrap().there, [true]);
        write(&mut u, INTE, 1 << 12);
        script.lock().unwrap().packets.push_back(UsbPacket::Reset);
        assert!(run(&mut u, 10));
        write(&mut u, ADDR_ENDP, 9);
        write(&mut u, SIE_STATUS, 0xFFFF_FFFF);
        // IN of endpoint 0: two packets; OUT of endpoint 2: one, sent twice
        u.dpram[0x100..0x103].copy_from_slice(b"abc");
        let ready = AVAILABLE | FULL | LAST | DATA1 | 3;
        u.write_dpram(0x80, u32::from(ready), 4);
        u.write_dpram(8 * 2 + 4, EP_ENABLE | EP_INT_PER_BUFFER | 0x400, 4);
        u.write_dpram(0x80 + 8 * 2 + 4, u32::from(AVAILABLE | 64), 4);
        let again = UsbPacket::Out(9, 2, false, b"sent".to_vec());
        script.lock().unwrap().packets.extend([
            UsbPacket::Setup(8, [0; 8]),
            UsbPacket::Setup(9, *b"requests"),
            UsbPacket::In(9, 0),
            UsbPacket::In(9, 0),
            UsbPacket::In(9, 1),
            again.clone(),
            again.clone(),
        ]);
        run(&mut u, 11_000);
        assert_eq!(u.dpram[..8], *b"requests");
        assert_eq!(u.read32(BUFF_STATUS), 1 | 1 << 5);
        assert_eq!(u.dpram[0x400..0x404], *b"sent");
        // The next buffer waits for DATA1: the same packet again is dropped
        u.write_dpram(0x94, u32::from(AVAILABLE | DATA1 | 64), 4);
        run(&mut u, 100);
        script.lock().unwrap().packets.push_back(again);
        run(&mut u, 100);
        assert_eq!(u.read_dpram(0x94, 2) as u16 & FULL, 0);
        assert_ne!(u.read32(SIE_STATUS) & DATA_SEQ_ERROR, 0);
        use UsbReply::{Ack, Data, Nak, Nothing};
        assert_eq!(
            script.lock().unwrap().replies,
            [
                Nothing,
                Ack,
                Data(true, b"abc".to_vec()),
                Nak,
                Nothing,
                Ack,
                Nak,
                Ack
            ]
        );
        // The host goes: after 3 ms without a frame the bus is suspended
        assert_eq!(u.read32(SIE_STATUS) & SUSPENDED, 0);
        u.plug(None);
        run(&mut u, 3100);
        assert_ne!(u.read32(SIE_STATUS) & SUSPENDED, 0);
        assert_eq!(script.lock().unwrap().there, [true, false]);
    }

    /// As TinyUSB 0.18 does it with an IN of more than 64 bytes; and endpoint 0
    /// with SIE_CTRL's bits.
    #[test]
    fn device_interrupt_per_two_buffers() {
        for endpoint in [0, 1] {
            let script = Arc::new(Mutex::new(Script::default()));
            let mut u = UsbCtrl::new(IRQ_USBCTRL_IRQ);
            u.plug(Some(UsbPlug::Host(Box::new(Scripted(script.clone())))));
            write(&mut u, MAIN_CTRL, CONTROLLER_EN);
            let how = EP_DOUBLE | EP_INT_PER_PAIR;
            write(&mut u, SIE_CTRL, PULLUP_EN | how);
            u.write_dpram(8, EP_ENABLE | how | 0x100, 4);
            u.dpram[0x100..0x140].fill(1);
            u.dpram[0x140..0x180].fill(2);
            let of = |more: u16| u32::from(AVAILABLE | FULL | 64 | more);
            let buffers = 0x80 + 8 * u32::from(endpoint);
            u.write_dpram(buffers, of(SEL) | of(DATA1 | LAST) << 16, 4);
            let bit = 1 << (2 * endpoint);
            for status in [0, bit] {
                let packet = UsbPacket::In(0, endpoint);
                script.lock().unwrap().packets.push_back(packet);
                run(&mut u, 500);
                assert_eq!(u.read32(BUFF_STATUS), status);
            }
            assert_eq!(
                script.lock().unwrap().replies,
                [
                    UsbReply::Data(false, vec![1; 64]),
                    UsbReply::Data(true, vec![2; 64])
                ]
            );
        }
    }

    // --- Bus-level integration -------------------------------------------

    #[test]
    fn bus_routes_main_ctrl_round_trip_at_canonical_alias() {
        let mut bus = Bus::new();
        release_usbctrl(&mut bus);
        bus.write32(USBCTRL_REGS_BASE + MAIN_CTRL, 0x0000_0001, 0);
        assert_eq!(bus.read32(USBCTRL_REGS_BASE + MAIN_CTRL, 0), 0x0000_0001);
    }

    #[test]
    fn bus_routes_sie_status_w1c_via_bitset_alias() {
        let mut bus = Bus::new();
        release_usbctrl(&mut bus);
        // Write SIE_STATUS via APB BITSET alias (+0x2000). Stub still
        // reads 0.
        bus.write32(
            USBCTRL_REGS_BASE + SIE_STATUS + 0x2000,
            (1 << 19) | (1 << 18),
            0,
        );
        assert_eq!(bus.read32(USBCTRL_REGS_BASE + SIE_STATUS, 0), 0);
    }

    #[test]
    fn bus_dpram_word_round_trip() {
        let mut bus = Bus::new();
        release_usbctrl(&mut bus);
        bus.write32(USBCTRL_DPRAM_BASE + 0x200, 0xDEAD_BEEF, 0);
        assert_eq!(bus.read32(USBCTRL_DPRAM_BASE + 0x200, 0), 0xDEAD_BEEF);
    }

    #[test]
    fn bus_dpram_byte_halfword_round_trip() {
        let mut bus = Bus::new();
        release_usbctrl(&mut bus);
        bus.write8(USBCTRL_DPRAM_BASE + 0x300, 0x11, 0);
        bus.write8(USBCTRL_DPRAM_BASE + 0x301, 0x22, 0);
        bus.write16(USBCTRL_DPRAM_BASE + 0x302, 0x4433, 0);
        assert_eq!(bus.read32(USBCTRL_DPRAM_BASE + 0x300, 0), 0x4433_2211);
        assert_eq!(bus.read16(USBCTRL_DPRAM_BASE + 0x300, 0), 0x2211);
        assert_eq!(bus.read8(USBCTRL_DPRAM_BASE + 0x303, 0), 0x44);
    }

    #[test]
    fn bus_reads_zero_while_held_in_reset() {
        let mut bus = Bus::new();
        // Don't release USBCTRL; reads must return 0.
        bus.write32(USBCTRL_REGS_BASE + MAIN_CTRL, 0x1, 0);
        assert_eq!(
            bus.read32(USBCTRL_REGS_BASE + MAIN_CTRL, 0),
            0,
            "writes dropped + reads return 0 while USBCTRL held in reset",
        );
    }

    /// Emulator-level: run the pico-sdk init sequence through the
    /// real `Bus`, assert NVIC line 14 (IRQ_USBCTRL_IRQ) is never
    /// pending on either core. Stub never raises, so this is the
    /// invariant we lock in.
    #[test]
    fn usb_irq_stays_low_through_full_init() {
        use crate::{Config, Emulator};
        let mut emu = Emulator::new(Config::default());
        emu.bus.write32(RESETS_CLR, 1 << RESET_USBCTRL, 0);
        emu.bus.write32(USBCTRL_REGS_BASE + USB_MUXING, 0x9, 0);
        emu.bus.write32(USBCTRL_REGS_BASE + USB_PWR, 0xA0, 0);
        emu.bus.write32(USBCTRL_REGS_BASE + MAIN_CTRL, 0x1, 0);
        emu.bus.write32(USBCTRL_REGS_BASE + SIE_CTRL, 0x10000, 0);
        // Read SIE_STATUS via the bus to give the stub a chance to
        // mistakenly raise — it must not.
        let _ = emu.bus.read32(USBCTRL_REGS_BASE + SIE_STATUS, 0);
        let _ = emu.bus.read32(USBCTRL_REGS_BASE + SIE_STATUS, 0);
        for core in 0..2usize {
            let pending = emu.bus.atomics.irq_pending_load(core);
            assert_eq!(
                pending & (1u64 << IRQ_USBCTRL_IRQ),
                0,
                "core {core}: USB IRQ must stay low through init (irq_pending = {pending:#X})",
            );
        }
    }
}

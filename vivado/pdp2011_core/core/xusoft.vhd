--
-- xusoft.vhd - DEUNA port registers (PCSR0-3) for a SOFTWARE DEUNA running in
-- pdp11-hostd on the Zynq PS.
--
-- This is the guest-facing half of xu.vhd and nothing else. xu.vhd contains a
-- complete DEUNA built as a SECOND, EMBEDDED PDP-11 (cpu0/mmu0/kl0/kw0)
-- running pre-assembled upstream microcode (xubw.mac), which reaches the PCSR
-- registers over its own private local unibus at o"774510" and moves packet
-- data with its own DMA engine (xubm/xubf/xuaxi). That works, but it costs:
--
--   - ~2800 LUTs and 6.5 block RAM tiles for the embedded CPU and microcode;
--   - a fixed 1530-byte DMA in EACH direction on every poll of its main loop,
--     packet or no packet, word at a time on the gated cpuclk (max 12.5 MHz -
--     see ddr_mem.vhd's min_half_cycles) - about 370 us of bus time burnt per
--     idle poll;
--   - a full Linux UIO interrupt round-trip inside that same poll, because
--     xuaxi.vhd's run engine blocks in s_wait_daemon until the daemon answers;
--   - one frame per direction per run, handed to the guest BLIND: if the
--     guest's receive ring has no free descriptor, xubw.mac discards the frame
--     at `pktin` with no error flag and no counter. There is no back-pressure
--     anywhere in that design.
--
-- The observation this module is built on: PDP-11 main memory is PS DDR (a
-- no-map reserved region at 0x1F800000 - see ddr_mem.vhd's ddr_base and
-- system-user.dtsi), so Linux can mmap the guest's own memory directly. The
-- ARM can therefore BE the DEUNA: walk the descriptor rings, move packet
-- payloads with ordinary loads and stores, and drive the PCSRs - everything
-- cpu0 was doing, at ARM speed, with printf available.
--
-- So this module keeps xu.vhd's PCSR block and BR5 interrupt state machine
-- EXACTLY as they are - the guest sees a bit-identical device at o"774510",
-- vector o"120", BR5 - and replaces only the other side: where xu.vhd exposes
-- the registers to cpu0 over a local unibus, this exposes them over AXI-Lite
-- to pdp11-hostd. There is no npr/bus_master_* interface at all; the PS
-- reaches guest memory itself, so this module is never a bus master and never
-- competes for NPR (which also means the guest CPU stops being stalled while
-- packets move - a second, independent speed win).
--
-- xu.vhd, xuaxi.vhd, xubf.vhd and the whole microcode path stay in the tree and
-- stay buildable. have_xu (xu.vhd) and have_xu_soft (this file) must NEVER both
-- be 1 - they decode the same unibus address. See zynq_top.vhd.
--
--
-- AXI-Lite register map (32-bit data, byte addresses, 64K window)
--
--   0x00 PCSR0     (R)  exactly the word the microcode used to read over its
--                       local unibus: seri pcei rxi txi dni rcbi 0 usci
--                       intr inte rset pcmw port_command(3:0). Note rset and
--                       pcmw are visible HERE and not in the guest-side read -
--                       same asymmetry xu.vhd has.
--   0x04 PCSR1     (R)  xpwr icab self_test(13:8) pcto 000 state(3:0)
--   0x08 PCSR2     (R)  pcbb(15:1) & '0'   - PCB base address, low
--   0x0C PCSR3     (R)  pcbb(17:16)        - PCB base address, high
--   0x10 CMD       (W)  op = wdata(19:16), payload = wdata(15:0):
--                         1 SET_EVENTS  payload(15:8) SETS the event bits
--                                       seri/pcei/rxi/txi/dni/rcbi/usci that
--                                       are 1; bits that are 0 are left alone
--                         4 CLR_EVENTS  the same, but clears them
--                         2 CLR_FLAGS   payload(0) clears pcmw,
--                                       payload(1) clears rset
--                         3 SET_PCSR1   payload(3:0) -> state nibble,
--                                       payload(15) xpwr, (14) icab,
--                                       (13:8) self_test, (7) pcto
--                         5 SET_UBM_SEL payload(4:0) selects which UNIBUS map
--                                       entry the UBM register below reports.
--                                       Uses the same handshake as every
--                                       other command, so cmd_busy going low
--                                       is also "the selected entry is now
--                                       valid to read" - no second CDC path
--
--                       SET_EVENTS/CLR_EVENTS are deliberately read-modify-
--                       write-free: they set or clear the named bits in place
--                       rather than assigning all seven at once the way the
--                       microcode's odd-byte write to its local PCSR0 did.
--                       That matters because the GUEST clears these same bits
--                       (write-one-to-clear, in the guest-side decode below)
--                       completely asynchronously. Had the daemon needed to
--                       read PCSR0, modify it and write it back, a guest clear
--                       landing between its read and its write would be lost -
--                       resurrecting an interrupt the guest had just
--                       acknowledged, which presents as a spurious or stuck
--                       interrupt and is exactly the kind of fault that costs
--                       days on hardware. Making the PL do it in one cycle
--                       removes the race rather than narrowing it.
--   0x1C STATUS    (R)  bit0  = pcmw   (guest wrote a port command)
--                       bit1  = rset   (guest asked for a port reset)
--                       bit2  = reset_seen, sticky - a unibus INIT has
--                               happened since the daemon last acked it, so
--                               every PCSR and all daemon-side port state is
--                               stale and the port must be re-initialised
--                       bit3  = cmd_busy (a CMD is still crossing into the
--                               nclk domain - see the handshake note below)
--                       bits 15:8  = count of guest writes to PCSR0, wrapping
--                       bits 23:16 = count of CMDs dropped because cmd_busy
--                               was set (should never move; see below)
--   0x20 RESET_ACK (W)  clears STATUS bit2
--   0x28 UBM      (R)  the UNIBUS map entry selected by the most recent
--                       SET_UBM_SEL command: bits 21:0 = the 22-bit physical
--                       offset, bit 24 = the map is ENABLED (MMR3<5>).
--
--                       This exists because a device implemented on the PS
--                       reaches guest memory directly and therefore has to
--                       redo, in software, the address translation the PL
--                       does for free. mmu.vhd puts a bus master's 18-bit
--                       address through the UNIBUS map - phys =
--                       ubmo[addr(17:13)] + addr(12:0) - whenever MMR3<5> is
--                       set, which 2.11BSD does on an 11/70. Without this the
--                       daemon reads whatever happens to live at the
--                       untranslated address: measured on hardware, a PCB at
--                       UNIBUS 0460000 actually lives at physical 0300000.
--   0x24 HEARTBEAT (R)  free-running counter in the nclk domain. Proves the
--                       PDP-11 clock domain is alive and not held in reset.
--                       Cheap, and this project's debugging history says to
--                       keep one (see xuaxi.vhd's own HEARTBEAT note).
--
-- irq is LEVEL-triggered and is exactly `pcmw or rset` - precisely the
-- condition the microcode's main loop serviced at its `pcsrsrv` label. So the
-- daemon is woken for real port commands only, not thousands of times a second
-- for empty polls the way the xuaxi design had to be.
--
-- Both the irq and STATUS bits 0/1 are driven from the SAME synchronised
-- registers, so "interrupt asserted" and "STATUS says why" can never disagree.
--
--
-- Clock-domain crossing
--
-- The PCSR bits live in the nclk domain - that is the gated cpuclk, at most
-- 12.5 MHz and stretched further on every guest memory access (ddr_mem.vhd) -
-- while AXI runs at a steady 100 MHz. That crossing is the one genuinely risky
-- piece of logic in this file, so it is kept to a single channel:
--
--   PS -> PDP-11: one CMD register with one 4-phase request/ack handshake,
--   the same shape as sddisk.vhd's read_start/read_done and xuaxi.vhd's
--   run_req/run_done_lvl. Every write the daemon can make goes through this
--   one path, so there is exactly one crossing to get right rather than one
--   per register.
--
--   The AXI write is acknowledged IMMEDIATELY (BVALID does not wait for the
--   handshake to complete) and cmd_busy reports the handshake still running.
--   This is deliberate: holding BVALID would block the ARM in an
--   uninterruptible store for as long as the PDP-11 clock is stretched, and
--   would hang the daemon outright if cpuclk ever stopped. A CMD arriving
--   while cmd_busy is set is DROPPED and counted in STATUS bits 23:16 rather
--   than silently corrupting the one in flight. In practice the daemon issues
--   one command per interrupt and reads STATUS in between, so that counter
--   should never move - if it does, the daemon is writing faster than it
--   should and the log should say so.
--
--   PDP-11 -> PS: the PCSR values, the two counters and the heartbeat are
--   plain 2-FF synchronised registers with no gray coding. Same relaxed
--   treatment (and same rationale) as xuaxi.vhd's diagnostic registers: the
--   daemon reads them after an interrupt, when the guest is waiting for a
--   response and they are quiescent, and the counters are advisory only.
--
--   One consequence the daemon must respect: after issuing CLR_FLAGS, wait for
--   cmd_busy to drop AND for STATUS bits 0/1 to read back clear before
--   re-arming the UIO interrupt. Re-arming while the level is still asserted
--   just produces one spurious wake, which the daemon's existing
--   check-STATUS-before-blocking guard already absorbs - but waiting is free
--   and keeps the log clean.
--

library IEEE;
use IEEE.STD_LOGIC_1164.ALL;
use IEEE.STD_LOGIC_ARITH.ALL;
use IEEE.STD_LOGIC_UNSIGNED.ALL;

entity xusoft is
   port(
-- guest unibus slave interface - identical to xu.vhd's
      base_addr : in std_logic_vector(17 downto 0);
      ivec : in std_logic_vector(8 downto 0);

      br : out std_logic;
      bg : in std_logic;
      int_vector : out std_logic_vector(8 downto 0);

      bus_addr_match : out std_logic;
      bus_addr : in std_logic_vector(17 downto 0);
      bus_dati : out std_logic_vector(15 downto 0);
      bus_dato : in std_logic_vector(15 downto 0);
      bus_control_dati : in std_logic;
      bus_control_dato : in std_logic;
      bus_control_datob : in std_logic;

-- AXI-Lite slave (PS / pdp11-hostd side)
      s_axi_aclk    : in  std_logic := '0';
      s_axi_aresetn : in  std_logic := '1';
      s_axi_awaddr  : in  std_logic_vector(15 downto 0) := (others => '0');
      s_axi_awvalid : in  std_logic := '0';
      s_axi_awready : out std_logic;
      s_axi_wdata   : in  std_logic_vector(31 downto 0) := (others => '0');
      s_axi_wstrb   : in  std_logic_vector(3 downto 0) := (others => '0');
      s_axi_wvalid  : in  std_logic := '0';
      s_axi_wready  : out std_logic;
      s_axi_bresp   : out std_logic_vector(1 downto 0);
      s_axi_bvalid  : out std_logic;
      s_axi_bready  : in  std_logic := '0';
      s_axi_araddr  : in  std_logic_vector(15 downto 0) := (others => '0');
      s_axi_arvalid : in  std_logic := '0';
      s_axi_arready : out std_logic;
      s_axi_rdata   : out std_logic_vector(31 downto 0);
      s_axi_rresp   : out std_logic_vector(1 downto 0);
      s_axi_rvalid  : out std_logic;
      s_axi_rready  : in  std_logic := '0';

      irq : out std_logic;

-- read-only UNIBUS map tap from mmu.vhd - see the UBM register above
      ubm_index : out std_logic_vector(4 downto 0);
      ubm_data : in std_logic_vector(21 downto 0) := (others => '0');
      ubm_enable : in std_logic := '0';

-- flags
      have_xu_soft : in integer range 0 to 1 := 0;

-- clock & reset
      nclk : in std_logic;
      reset : in std_logic
   );
end xusoft;

architecture implementation of xusoft is

   signal base_addr_match : std_logic;

-- PCSR state, nclk domain. Names and bit layout copied verbatim from xu.vhd so
-- the two files stay diffable.

   signal interrupt_trigger : std_logic := '0';
   type interrupt_state_type is (
      i_idle,
      i_req,
      i_wait
   );
   signal interrupt_state : interrupt_state_type := i_idle;

   signal pcsr0_seri : std_logic := '0';
   signal pcsr0_pcei : std_logic := '0';
   signal pcsr0_rxi : std_logic := '0';
   signal pcsr0_txi : std_logic := '0';
   signal pcsr0_dni : std_logic := '0';
   signal pcsr0_rcbi : std_logic := '0';
   signal pcsr0_usci : std_logic := '0';
   signal pcsr0_intr : std_logic := '0';
   signal pcsr0_inte : std_logic := '0';
   signal pcsr0_rset : std_logic := '0';
   signal pcsr0_pcmw : std_logic := '0';
   signal pcsr0_port_command : std_logic_vector(3 downto 0) := "0000";

   signal pcsr1_xpwr : std_logic := '0';
   signal pcsr1_icab : std_logic := '0';
   signal pcsr1_self_test : std_logic_vector(13 downto 8) := "000000";
   signal pcsr1_pcto : std_logic := '0';
   signal pcsr1_state : std_logic_vector(3 downto 0) := "0010";

   signal pcsr2_pcbb : std_logic_vector(15 downto 1) := "000000000000000";
   signal pcsr3_pcbb : std_logic_vector(17 downto 16) := "00";

   -- count of guest writes to PCSR0. Advisory: lets the daemon notice it
   -- missed a command entirely (the counter jumped by more than one between
   -- two services), which is otherwise completely invisible.
   signal guest_wr_count : std_logic_vector(7 downto 0) := (others => '0');

   -- free-running heartbeat, nclk domain - see the header.
   signal heartbeat_ctr : std_logic_vector(31 downto 0) := (others => '0');

   -- UNIBUS map tap. ubm_index_r is set by SET_UBM_SEL in the nclk domain and
   -- drives mmu.vhd's combinational read port; ubm_latch samples the answer a
   -- cycle later, so by the time cmd_busy drops the value is settled and the
   -- AXI side can just read it.
   signal ubm_index_r : std_logic_vector(4 downto 0) := "00000";
   signal ubm_latch : std_logic_vector(22 downto 0) := (others => '0');

-- CMD handshake. cmd_req/cmd_op/cmd_payload are driven ONLY by the AXI
-- process; cmd_ack ONLY by the nclk process. Every other signal in this file
-- likewise has exactly one driving process - a direct lesson from this
-- project's history of multi-driver-net synthesis errors on earlier DEUNA
-- attempts (see docs/xu-networking-plan.md).

   constant op_set_events : std_logic_vector(3 downto 0) := "0001";
   constant op_clr_flags  : std_logic_vector(3 downto 0) := "0010";
   constant op_set_pcsr1  : std_logic_vector(3 downto 0) := "0011";
   constant op_clr_events : std_logic_vector(3 downto 0) := "0100";
   constant op_set_ubm    : std_logic_vector(3 downto 0) := "0101";

   signal cmd_req     : std_logic := '0';                     -- AXI domain
   signal cmd_op      : std_logic_vector(3 downto 0) := "0000";
   signal cmd_payload : std_logic_vector(15 downto 0) := (others => '0');
   signal cmd_ack     : std_logic := '0';                     -- nclk domain

   signal cmd_req_s : std_logic_vector(1 downto 0) := "00";   -- into nclk
   signal cmd_ack_s : std_logic_vector(1 downto 0) := "00";   -- into AXI

-- AXI-domain signals - driven only by the AXI process.

   signal axi_awready : std_logic := '0';
   signal axi_wready  : std_logic := '0';
   signal axi_bvalid  : std_logic := '0';
   signal axi_arready : std_logic := '0';
   signal axi_rvalid  : std_logic := '0';
   signal axi_rdata   : std_logic_vector(31 downto 0) := (others => '0');

   signal cmd_overrun : std_logic_vector(7 downto 0) := (others => '0');
   signal reset_seen  : std_logic := '0';

   -- composed nclk-domain views, 2-FF synchronised into the AXI domain
   signal pcsr0_word : std_logic_vector(15 downto 0);
   signal pcsr1_word : std_logic_vector(15 downto 0);

   signal pcsr0_sync1, pcsr0_sync2 : std_logic_vector(15 downto 0) := (others => '0');
   signal pcsr1_sync1, pcsr1_sync2 : std_logic_vector(15 downto 0) := (others => '0');
   signal pcsr2_sync1, pcsr2_sync2 : std_logic_vector(15 downto 0) := (others => '0');
   signal pcsr3_sync1, pcsr3_sync2 : std_logic_vector(1 downto 0) := (others => '0');
   signal flags_sync1, flags_sync2 : std_logic_vector(1 downto 0) := (others => '0');
   signal gwrc_sync1, gwrc_sync2   : std_logic_vector(7 downto 0) := (others => '0');
   signal hb_sync1, hb_sync2       : std_logic_vector(31 downto 0) := (others => '0');
   signal reset_sync1, reset_sync2 : std_logic := '0';
   signal ubm_sync1, ubm_sync2 : std_logic_vector(22 downto 0) := (others => '0');

begin

   base_addr_match <= '1' when base_addr(17 downto 3) = bus_addr(17 downto 3) and have_xu_soft = 1 else '0';
   bus_addr_match <= base_addr_match;

   s_axi_awready <= axi_awready;
   s_axi_wready  <= axi_wready;
   s_axi_bvalid  <= axi_bvalid;
   s_axi_bresp   <= "00";
   s_axi_arready <= axi_arready;
   s_axi_rvalid  <= axi_rvalid;
   s_axi_rdata   <= axi_rdata;
   s_axi_rresp   <= "00";

   -- Level-triggered, and derived from the same synchronised bits STATUS
   -- reports, so the interrupt and the reason for it can never disagree.
   irq <= flags_sync2(0) or flags_sync2(1);

   -- On the cycle a SET_UBM_SEL is applied, drive the NEW index straight out
   -- combinationally instead of waiting for ubm_index_r to be registered.
   -- Otherwise ubm_latch below captures the PREVIOUS entry on that cycle and
   -- only catches up one nclk cycle later - while cmd_ack (and so the daemon's
   -- cmd_busy) drops immediately, so the daemon would be told "your selection
   -- is ready" and read a stale entry. nclk is at most 12.5 MHz and
   -- cmd_payload has been stable throughout the 2-FF crossing of cmd_req, so
   -- this is the same "data stable while the request crosses" guarantee every
   -- other op already relies on.
   ubm_index <= cmd_payload(4 downto 0)
      when cmd_req_s(1) = '1' and cmd_ack = '0' and cmd_op = op_set_ubm
      else ubm_index_r;

   pcsr0_intr <= '1' when pcsr0_seri = '1' or pcsr0_pcei = '1' or pcsr0_rxi = '1' or pcsr0_txi = '1' or pcsr0_dni = '1' or pcsr0_rcbi = '1' or pcsr0_usci = '1' else '0';

   -- the PS-side view of PCSR0 - includes rset and pcmw, exactly as the
   -- microcode's local-unibus read did (the guest-side read below does not)
   pcsr0_word <= pcsr0_seri & pcsr0_pcei & pcsr0_rxi & pcsr0_txi & pcsr0_dni & pcsr0_rcbi & "0" & pcsr0_usci
      & pcsr0_intr & pcsr0_inte & pcsr0_rset & pcsr0_pcmw & pcsr0_port_command;
   pcsr1_word <= pcsr1_xpwr & pcsr1_icab & pcsr1_self_test & pcsr1_pcto & "000" & pcsr1_state;

   -- ============ PCSR registers + guest interrupt (nclk domain) ============
   --
   -- Everything in this process except the CMD arm is lifted verbatim from
   -- xu.vhd's own PCSR process - the interrupt state machine, the guest-side
   -- read decode, and the guest-side write decode including its write-1-to-
   -- clear odd-byte path. Only the "register access from the xu cpu" half at
   -- the end of xu.vhd's process is replaced, by the CMD handshake.
   process(nclk, reset)
   begin
      if nclk = '1' and nclk'event then
         if reset = '1' then

            br <= '0';
            interrupt_trigger <= '0';
            interrupt_state <= i_idle;

            pcsr0_seri <= '0';
            pcsr0_pcei <= '0';
            pcsr0_rxi <= '0';
            pcsr0_txi <= '0';
            pcsr0_dni <= '0';
            pcsr0_rcbi <= '0';
            pcsr0_usci <= '0';
            pcsr0_inte <= '0';
            pcsr0_rset <= '0';
            pcsr0_pcmw <= '0';
            pcsr0_port_command <= "0000";

            pcsr1_xpwr <= '0';
            pcsr1_icab <= '0';
            pcsr1_self_test <= "000000";
            pcsr1_pcto <= '0';
            pcsr1_state <= "0010"; -- ready
            pcsr2_pcbb <= "000000000000000";
            pcsr3_pcbb <= "00";

            guest_wr_count <= (others => '0');
            cmd_ack <= '0';
            cmd_req_s <= "00";
            ubm_index_r <= "00000";
            ubm_latch <= (others => '0');

         else
            if have_xu_soft = 1 then

               case interrupt_state is

                  when i_idle =>

                     br <= '0';
                     if pcsr0_inte = '1' and pcsr0_intr = '1' then
                        if interrupt_trigger = '0' then
                           interrupt_state <= i_req;
                           br <= '1';
                           interrupt_trigger <= '1';
                        end if;
                     else
                        interrupt_trigger <= '0';
                     end if;

                  when i_req =>
                     if bg = '1' then
                        int_vector <= ivec;
                        br <= '0';
                        interrupt_state <= i_wait;
                     end if;

                  when i_wait =>
                     if bg = '0' then
                        interrupt_state <= i_idle;
                     end if;

                  when others =>
                     interrupt_state <= i_idle;

               end case;
            else
               br <= '0';
            end if;

            if have_xu_soft = 1 then

-- register access from the main cpu to the xu as peripheral
               if base_addr_match = '1' and bus_control_dati = '1' then

                  case bus_addr(2 downto 1) is
                     when "00" =>
                        bus_dati <= pcsr0_seri & pcsr0_pcei & pcsr0_rxi & pcsr0_txi & pcsr0_dni & pcsr0_rcbi & "0" & pcsr0_usci
                           & pcsr0_intr & pcsr0_inte & "00" & pcsr0_port_command;

                     when "01" =>
                        bus_dati <= pcsr1_xpwr & pcsr1_icab & pcsr1_self_test & pcsr1_pcto & "001" & pcsr1_state;

                     when "10" =>
                        bus_dati <= pcsr2_pcbb & "0";

                     when "11" =>
                        bus_dati <= "00000000000000" & pcsr3_pcbb;

                     when others =>
                        bus_dati <= (others => '0');

                  end case;
               end if;

               if base_addr_match = '1' and bus_control_dato = '1' then

                  if bus_control_datob = '0' or (bus_control_datob = '1' and bus_addr(0) = '0') then

                     case bus_addr(2 downto 1) is
                        when "00" =>
                           if bus_dato(5) = '1' then
                              pcsr0_rset <= '1';
                           end if;

                           interrupt_trigger <= '0';

                           if pcsr0_inte /= bus_dato(6) then
                              pcsr0_inte <= bus_dato(6);
                           else
                              pcsr0_port_command <= bus_dato(3 downto 0);
                              pcsr0_dni <= '0';
                              pcsr0_pcmw <= '1';                               -- flag command written
                              guest_wr_count <= guest_wr_count + 1;
                           end if;

                        when "10" =>
                           pcsr2_pcbb(7 downto 1) <= bus_dato(7 downto 1);

                        when "11" =>
                           pcsr3_pcbb <= bus_dato(1 downto 0);

                        when others =>
                           null;

                     end case;
                  end if;

                  if bus_control_datob = '0' or (bus_control_datob = '1' and bus_addr(0) = '1') then

                     case bus_addr(2 downto 1) is
                        when "00" =>

                           interrupt_trigger <= '0';

                           if bus_dato(15) = '1' then
                              pcsr0_seri <= '0';
                           end if;
                           if bus_dato(14) = '1' then
                              pcsr0_pcei <= '0';
                           end if;
                           if bus_dato(13) = '1' then
                              pcsr0_rxi <= '0';
                           end if;
                           if bus_dato(12) = '1' then
                              pcsr0_txi <= '0';
                           end if;
                           if bus_dato(11) = '1' then
                              pcsr0_dni <= '0';
                           end if;
                           if bus_dato(10) = '1' then
                              pcsr0_rcbi <= '0';
                           end if;
                           if bus_dato(8) = '1' then
                              pcsr0_usci <= '0';
                           end if;

                        when "10" =>
                           pcsr2_pcbb(15 downto 8) <= bus_dato(15 downto 8);

                        when others =>
                           null;

                     end case;
                  end if;

               end if;

-- register access from the PS (pdp11-hostd) - this is what replaces xu.vhd's
-- "register access from the xu cpu" block. 4-phase: act on the synchronised
-- request going high, hold cmd_ack until the far end drops the request.
               ubm_latch <= ubm_enable & ubm_data;

               cmd_req_s <= cmd_req_s(0) & cmd_req;

               if cmd_req_s(1) = '1' then
                  if cmd_ack = '0' then
                     cmd_ack <= '1';

                     case cmd_op is

                        -- Set only the bits the daemon asked for, leaving
                        -- the rest untouched - see the CMD note in the header
                        -- for why this is not an assignment.
                        when op_set_events =>
                           if cmd_payload(15) = '1' then pcsr0_seri <= '1'; end if;
                           if cmd_payload(14) = '1' then pcsr0_pcei <= '1'; end if;
                           if cmd_payload(13) = '1' then pcsr0_rxi  <= '1'; end if;
                           if cmd_payload(12) = '1' then pcsr0_txi  <= '1'; end if;
                           if cmd_payload(11) = '1' then pcsr0_dni  <= '1'; end if;
                           if cmd_payload(10) = '1' then pcsr0_rcbi <= '1'; end if;
                           if cmd_payload(8)  = '1' then pcsr0_usci <= '1'; end if;

                        -- ...and the mirror image. The guest's own write-one-
                        -- to-clear path above stays exactly as it was; this is
                        -- an additional way in, for the cases where the port
                        -- itself retracts an event (SELFTEST clearing USCI,
                        -- for instance).
                        when op_clr_events =>
                           if cmd_payload(15) = '1' then pcsr0_seri <= '0'; end if;
                           if cmd_payload(14) = '1' then pcsr0_pcei <= '0'; end if;
                           if cmd_payload(13) = '1' then pcsr0_rxi  <= '0'; end if;
                           if cmd_payload(12) = '1' then pcsr0_txi  <= '0'; end if;
                           if cmd_payload(11) = '1' then pcsr0_dni  <= '0'; end if;
                           if cmd_payload(10) = '1' then pcsr0_rcbi <= '0'; end if;
                           if cmd_payload(8)  = '1' then pcsr0_usci <= '0'; end if;

                        -- ...and its even-byte write, which is the only thing
                        -- that clears the command-written and reset flags
                        when op_clr_flags =>
                           if cmd_payload(0) = '1' then
                              pcsr0_pcmw <= '0';
                           end if;
                           if cmd_payload(1) = '1' then
                              pcsr0_rset <= '0';
                           end if;

                        when op_set_ubm =>
                           ubm_index_r <= cmd_payload(4 downto 0);

                        when op_set_pcsr1 =>
                           pcsr1_state     <= cmd_payload(3 downto 0);
                           pcsr1_pcto      <= cmd_payload(7);
                           pcsr1_self_test <= cmd_payload(13 downto 8);
                           pcsr1_icab      <= cmd_payload(14);
                           pcsr1_xpwr      <= cmd_payload(15);

                        when others =>
                           null;

                     end case;
                  end if;
               else
                  cmd_ack <= '0';
               end if;

            end if;

         end if;
      end if;
   end process;

   -- ============ heartbeat counter (nclk domain) ============
   -- Own signal, own process, deliberately outside the register process above
   -- so it can never interact with the PCSR or interrupt logic - same
   -- reasoning as xuaxi.vhd's heartbeat.
   process(nclk, reset)
   begin
      if nclk = '1' and nclk'event then
         if reset = '1' then
            heartbeat_ctr <= (others => '0');
         elsif have_xu_soft = 1 then
            heartbeat_ctr <= heartbeat_ctr + 1;
         end if;
      end if;
   end process;

   -- ============ AXI-Lite slave (s_axi_aclk domain) ============
   process(s_axi_aclk)
   begin
      if rising_edge(s_axi_aclk) then

         if s_axi_aresetn = '0' then
            axi_awready <= '0';
            axi_wready  <= '0';
            axi_bvalid  <= '0';
            axi_arready <= '0';
            axi_rvalid  <= '0';
            cmd_req     <= '0';
            cmd_ack_s   <= "00";
            cmd_overrun <= (others => '0');
            reset_seen  <= '0';
            pcsr0_sync1 <= (others => '0');
            pcsr0_sync2 <= (others => '0');
            pcsr1_sync1 <= (others => '0');
            pcsr1_sync2 <= (others => '0');
            pcsr2_sync1 <= (others => '0');
            pcsr2_sync2 <= (others => '0');
            pcsr3_sync1 <= (others => '0');
            pcsr3_sync2 <= (others => '0');
            flags_sync1 <= (others => '0');
            flags_sync2 <= (others => '0');
            gwrc_sync1  <= (others => '0');
            gwrc_sync2  <= (others => '0');
            hb_sync1    <= (others => '0');
            hb_sync2    <= (others => '0');
            reset_sync1 <= '0';
            reset_sync2 <= '0';
            ubm_sync1 <= (others => '0');
            ubm_sync2 <= (others => '0');

         else
            -- ---- AXI-Lite write channel ----
            -- BVALID is raised in the same cycle the write is accepted; the
            -- CMD handshake below runs on afterwards. See the header for why
            -- this must not block on the (possibly stretched) nclk domain.
            if axi_awready = '0' and s_axi_awvalid = '1' and s_axi_wvalid = '1' and axi_bvalid = '0' then
               axi_awready <= '1';
               axi_wready  <= '1';

               -- only the first 64 bytes decode; everything else in the 64K
               -- window is ignored rather than aliased onto a real register
               if s_axi_awaddr(15 downto 6) = "0000000000" then
                  case s_axi_awaddr(5 downto 2) is

                     when "0100" =>                           -- 0x10 CMD
                        if cmd_req = '0' and cmd_ack_s(1) = '0' then
                           cmd_op      <= s_axi_wdata(19 downto 16);
                           cmd_payload <= s_axi_wdata(15 downto 0);
                           cmd_req     <= '1';
                        else
                           cmd_overrun <= cmd_overrun + 1;
                        end if;

                     when "1000" =>                           -- 0x20 RESET_ACK
                        reset_seen <= '0';

                     when others =>
                        null;

                  end case;
               end if;

               axi_bvalid <= '1';
            else
               axi_awready <= '0';
               axi_wready  <= '0';
               if axi_bvalid = '1' and s_axi_bready = '1' then
                  axi_bvalid <= '0';
               end if;
            end if;

            -- ---- AXI-Lite read channel ----
            if axi_arready = '0' and s_axi_arvalid = '1' and axi_rvalid = '0' then
               axi_arready <= '1';

               case s_axi_araddr(5 downto 2) is

                  when "0000" =>                              -- 0x00 PCSR0
                     axi_rdata <= x"0000" & pcsr0_sync2;

                  when "0001" =>                              -- 0x04 PCSR1
                     axi_rdata <= x"0000" & pcsr1_sync2;

                  when "0010" =>                              -- 0x08 PCSR2
                     axi_rdata <= x"0000" & pcsr2_sync2;

                  when "0011" =>                              -- 0x0C PCSR3
                     axi_rdata <= x"0000" & "00000000000000" & pcsr3_sync2;

                  when "0111" =>                              -- 0x1C STATUS
                     axi_rdata <= x"00" & cmd_overrun & gwrc_sync2
                        & "0000" & (cmd_req or cmd_ack_s(1)) & reset_seen & flags_sync2(1) & flags_sync2(0);

                  when "1001" =>                              -- 0x24 HEARTBEAT
                     axi_rdata <= hb_sync2;

                  when "1010" =>                              -- 0x28 UBM
                     axi_rdata <= (others => '0');
                     axi_rdata(21 downto 0) <= ubm_sync2(21 downto 0);
                     axi_rdata(24) <= ubm_sync2(22);

                  when others =>
                     axi_rdata <= (others => '0');

               end case;

               axi_rvalid <= '1';
            else
               axi_arready <= '0';
               if axi_rvalid = '1' and s_axi_rready = '1' then
                  axi_rvalid <= '0';
               end if;
            end if;

            -- ---- CMD handshake, far end ----
            cmd_ack_s <= cmd_ack_s(0) & cmd_ack;
            if cmd_ack_s(1) = '1' then
               cmd_req <= '0';
            end if;

            -- ---- nclk-domain values, double-registered into this domain ----
            pcsr0_sync1 <= pcsr0_word;
            pcsr0_sync2 <= pcsr0_sync1;
            pcsr1_sync1 <= pcsr1_word;
            pcsr1_sync2 <= pcsr1_sync1;
            pcsr2_sync1 <= pcsr2_pcbb & "0";
            pcsr2_sync2 <= pcsr2_sync1;
            pcsr3_sync1 <= pcsr3_pcbb;
            pcsr3_sync2 <= pcsr3_sync1;
            flags_sync1 <= pcsr0_rset & pcsr0_pcmw;
            flags_sync2 <= flags_sync1;
            gwrc_sync1  <= guest_wr_count;
            gwrc_sync2  <= gwrc_sync1;
            hb_sync1    <= heartbeat_ctr;
            hb_sync2    <= hb_sync1;
            ubm_sync1   <= ubm_latch;
            ubm_sync2   <= ubm_sync1;

            -- A unibus INIT clears every PCSR and all of the daemon's port
            -- state along with it. The daemon cannot see that happen from the
            -- register values alone (they just quietly go to zero), so latch
            -- it here, in a domain the PDP-11 reset does not touch, and make
            -- the daemon ack it explicitly.
            reset_sync1 <= reset;
            reset_sync2 <= reset_sync1;
            if reset_sync2 = '1' then
               reset_seen <= '1';
               -- Abandon any CMD still in flight. The nclk process clears
               -- cmd_ack on reset but cannot clear cmd_req (wrong domain), so
               -- without this the command would be applied once reset lifts -
               -- e.g. a stale SET_EVENTS raising a spurious interrupt on a
               -- port that has just been initialised. Dropping it here is safe
               -- because reset_seen above already tells the daemon that every
               -- piece of port state is stale and must be rebuilt.
               cmd_req <= '0';
            end if;

         end if;
      end if;
   end process;

end implementation;

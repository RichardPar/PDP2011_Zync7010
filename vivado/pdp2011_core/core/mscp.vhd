--
-- mscp.vhd - UDA50-compatible MSCP port registers (IP/SA) for a SOFTWARE MSCP
-- controller running in pdp11-hostd on the Zynq PS.
--
-- Same split as xusoft.vhd (the software DEUNA): the guest sees a real UQSSP
-- port at o"772150" - IP at +0, SA at +2, BR5, vector programmed by the guest
-- in init step 1 - while everything behind it (the four-step init handshake,
-- the command and response rings, the MSCP command set, the disk images)
-- lives in C on the ARM. PDP-11 memory is PS DDR, so the daemon reaches the
-- comm area, the packets and the transfer buffers directly; this module is
-- never a bus master.
--
-- The guest-visible device, per the UQSSP spec:
--   IP read   returns 0, and is a POLL request: "scan the command ring".
--             In init step 3 with purge/poll test it is also the trigger for
--             step 4. This module just counts it; the daemon decides.
--   IP write  is a HARD INIT. SA drops to 0 here immediately (so a guest
--             that writes IP and then polls SA can never see a stale step
--             bit from the previous init), any pending interrupt is
--             cancelled, and the daemon is told; it then presents step 1.
--   SA read   returns whatever the daemon last set.
--   SA write  is a host-to-controller init word (steps 1-4). Latched and
--             counted; the daemon picks it up.
--
-- AXI-Lite register map (32-bit, byte addresses, 64K window)
--   0x00 SA       (R) the SA value the guest currently reads
--   0x04 SAW      (R) the most recent guest write to SA
--   0x08 COUNTS   (R) four 8-bit GRAY-coded event counters:
--                       7:0   IP reads   (polls)
--                       15:8  IP writes  (hard inits)
--                       23:16 SA writes
--                       31:24 unibus INITs (bus reset)
--                     The daemon keeps the last values it saw and acts on the
--                     difference, so nothing ever has to be cleared and no
--                     guest event can be lost between a read and a clear.
--                     Gray coding makes each counter safe to sample across
--                     the clock-domain crossing: one bit changes per event.
--   0x0C STATUS   (R) bit0 irq level (events since last CLR_IRQ),
--                     bit1 guest interrupt still pending (not yet granted),
--                     bit3 cmd_busy, bits 23:16 dropped-CMD count,
--                     bits 31:24 count of interrupts actually granted (gray)
--   0x10 CMD      (W) op = wdata(19:16), payload = wdata(15:0):
--                     1 SET_SA       payload -> SA
--                     2 CLR_IRQ      drop the PS interrupt level
--                     3 INT_REQ      raise BR5 at the programmed vector
--                     4 SET_VEC      payload(8:0) -> interrupt vector
--                     5 SET_UBM_SEL  payload(4:0) selects the UBM entry below
--                     6 INT_CANCEL   withdraw an interrupt not yet granted
--   0x14 HEARTBEAT(R) free-running nclk-domain counter
--   0x18 UBM      (R) selected UNIBUS map entry: 21:0 offset, bit 24 enable
--   0x1C VEC      (R) the programmed vector (diagnostic)
--
-- irq to the PS is a level: set by ANY guest event, cleared only by CLR_IRQ.
-- The daemon issues CLR_IRQ, waits for cmd_busy to drop, THEN reads COUNTS
-- and acts; an event landing after the clear re-raises the level, so a wakeup
-- can never be missed. Same single-CMD-channel, 4-phase handshake as
-- xusoft.vhd - see its header for the full clock-domain reasoning.
--

library IEEE;
use IEEE.STD_LOGIC_1164.ALL;
use IEEE.STD_LOGIC_ARITH.ALL;
use IEEE.STD_LOGIC_UNSIGNED.ALL;

entity mscp is
   port(
      base_addr : in std_logic_vector(17 downto 0);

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

      -- toggles on every guest command doorbell (IP read) and every
      -- interrupt the daemon raises: front-panel disk-activity light
      activity : out std_logic;

      ubm_index : out std_logic_vector(4 downto 0);
      ubm_data : in std_logic_vector(21 downto 0) := (others => '0');
      ubm_enable : in std_logic := '0';

      have_mscp : in integer range 0 to 1 := 0;

      nclk : in std_logic;
      reset : in std_logic
   );
end mscp;

architecture implementation of mscp is

   function bin2gray(b : std_logic_vector(7 downto 0)) return std_logic_vector is
   begin
      return b xor ('0' & b(7 downto 1));
   end function;

   signal base_addr_match : std_logic;

   type interrupt_state_type is (i_idle, i_req, i_wait);
   signal interrupt_state : interrupt_state_type := i_idle;
   signal int_pending : std_logic := '0';
   signal vec_r : std_logic_vector(8 downto 0) := (others => '0');

   signal sa_r  : std_logic_vector(15 downto 0) := (others => '0');
   signal saw_r : std_logic_vector(15 downto 0) := (others => '0');

   signal cnt_iprd : std_logic_vector(7 downto 0) := (others => '0');
   signal cnt_ipwr : std_logic_vector(7 downto 0) := (others => '0');
   signal cnt_sawr : std_logic_vector(7 downto 0) := (others => '0');
   signal cnt_init : std_logic_vector(7 downto 0) := (others => '0');
   signal cnt_gnt  : std_logic_vector(7 downto 0) := (others => '0');
   signal gray_word : std_logic_vector(31 downto 0) := (others => '0');
   signal gnt_gray  : std_logic_vector(7 downto 0) := (others => '0');

   -- previous-cycle access strobes, so each guest access counts ONCE however
   -- many nclk cycles the bus holds dati/dato
   signal rd_ip_d, wr_ip_d, wr_sa_d : std_logic := '0';
   signal reset_d : std_logic := '0';

   signal ev_flag : std_logic := '0';       -- irq level, nclk domain

   signal heartbeat_ctr : std_logic_vector(31 downto 0) := (others => '0');

   signal ubm_index_r : std_logic_vector(4 downto 0) := "00000";
   signal ubm_latch : std_logic_vector(22 downto 0) := (others => '0');

   constant op_set_sa     : std_logic_vector(3 downto 0) := "0001";
   constant op_clr_irq    : std_logic_vector(3 downto 0) := "0010";
   constant op_int_req    : std_logic_vector(3 downto 0) := "0011";
   constant op_set_vec    : std_logic_vector(3 downto 0) := "0100";
   constant op_set_ubm    : std_logic_vector(3 downto 0) := "0101";
   constant op_int_cancel : std_logic_vector(3 downto 0) := "0110";

   signal cmd_req     : std_logic := '0';
   signal cmd_op      : std_logic_vector(3 downto 0) := "0000";
   signal cmd_payload : std_logic_vector(15 downto 0) := (others => '0');
   signal cmd_ack     : std_logic := '0';
   signal cmd_req_s : std_logic_vector(1 downto 0) := "00";
   signal cmd_ack_s : std_logic_vector(1 downto 0) := "00";

   signal axi_awready : std_logic := '0';
   signal axi_wready  : std_logic := '0';
   signal axi_bvalid  : std_logic := '0';
   signal axi_arready : std_logic := '0';
   signal axi_rvalid  : std_logic := '0';
   signal axi_rdata   : std_logic_vector(31 downto 0) := (others => '0');
   signal cmd_overrun : std_logic_vector(7 downto 0) := (others => '0');

   signal sa_sync1, sa_sync2   : std_logic_vector(15 downto 0) := (others => '0');
   signal saw_sync1, saw_sync2 : std_logic_vector(15 downto 0) := (others => '0');
   signal cnt_sync1, cnt_sync2 : std_logic_vector(31 downto 0) := (others => '0');
   signal gnt_sync1, gnt_sync2 : std_logic_vector(7 downto 0) := (others => '0');
   signal fl_sync1, fl_sync2   : std_logic_vector(1 downto 0) := (others => '0');
   signal hb_sync1, hb_sync2   : std_logic_vector(31 downto 0) := (others => '0');
   signal ubm_sync1, ubm_sync2 : std_logic_vector(22 downto 0) := (others => '0');
   signal vec_sync1, vec_sync2 : std_logic_vector(8 downto 0) := (others => '0');

   signal rd_ip, wr_ip, wr_sa : std_logic;
   signal act_r : std_logic := '0';

begin

   base_addr_match <= '1' when base_addr(17 downto 2) = bus_addr(17 downto 2) and have_mscp = 1 else '0';
   bus_addr_match <= base_addr_match;

   rd_ip <= '1' when base_addr_match = '1' and bus_control_dati = '1' and bus_addr(1) = '0' else '0';
   wr_ip <= '1' when base_addr_match = '1' and bus_control_dato = '1' and bus_addr(1) = '0' else '0';
   wr_sa <= '1' when base_addr_match = '1' and bus_control_dato = '1' and bus_addr(1) = '1' else '0';

   bus_dati <= sa_r when bus_addr(1) = '1' else (others => '0');

   int_vector <= vec_r;
   activity <= act_r;

   s_axi_awready <= axi_awready;
   s_axi_wready  <= axi_wready;
   s_axi_bvalid  <= axi_bvalid;
   s_axi_bresp   <= "00";
   s_axi_arready <= axi_arready;
   s_axi_rvalid  <= axi_rvalid;
   s_axi_rdata   <= axi_rdata;
   s_axi_rresp   <= "00";

   irq <= fl_sync2(0);

   ubm_index <= cmd_payload(4 downto 0)
      when cmd_req_s(1) = '1' and cmd_ack = '0' and cmd_op = op_set_ubm
      else ubm_index_r;

   -- ============ guest registers + interrupt (nclk domain) ============
   process(nclk)
   begin
      if nclk = '1' and nclk'event then

         reset_d <= reset;

         if reset = '1' then
            br <= '0';
            interrupt_state <= i_idle;
            int_pending <= '0';
            vec_r <= (others => '0');
            sa_r <= (others => '0');
            rd_ip_d <= '0';
            wr_ip_d <= '0';
            wr_sa_d <= '0';
            cmd_ack <= '0';
            cmd_req_s <= "00";
            ubm_index_r <= "00000";
            -- one INIT event per reset pulse, counted on the leading edge;
            -- the counters themselves survive reset so the daemon can see it
            if reset_d = '0' and have_mscp = 1 then
               cnt_init <= cnt_init + 1;
               ev_flag <= '1';
            end if;

         elsif have_mscp = 1 then

            rd_ip_d <= rd_ip;
            wr_ip_d <= wr_ip;
            wr_sa_d <= wr_sa;

            -- ---- interrupt to the guest ----
            case interrupt_state is
               when i_idle =>
                  br <= '0';
                  if int_pending = '1' then
                     br <= '1';
                     interrupt_state <= i_req;
                  end if;
               when i_req =>
                  if int_pending = '0' then          -- cancelled before grant
                     br <= '0';
                     interrupt_state <= i_idle;
                  elsif bg = '1' then
                     br <= '0';
                     int_pending <= '0';
                     cnt_gnt <= cnt_gnt + 1;
                     interrupt_state <= i_wait;
                  end if;
               when i_wait =>
                  if bg = '0' then
                     interrupt_state <= i_idle;
                  end if;
               when others =>
                  interrupt_state <= i_idle;
            end case;

            -- ---- commands from the PS ----
            -- BEFORE the guest-event block on purpose: when both land in the
            -- same cycle the guest event must win (a CLR_IRQ must not eat a
            -- poll; an IP write must beat a SET_SA / INT_REQ).
            ubm_latch <= ubm_enable & ubm_data;
            cmd_req_s <= cmd_req_s(0) & cmd_req;

            if cmd_req_s(1) = '1' then
               if cmd_ack = '0' then
                  cmd_ack <= '1';
                  case cmd_op is
                     when op_set_sa =>
                        sa_r <= cmd_payload;
                     when op_clr_irq =>
                        ev_flag <= '0';
                     when op_int_req =>
                        int_pending <= '1';
                        act_r <= not act_r;
                     when op_set_vec =>
                        vec_r <= cmd_payload(8 downto 0);
                     when op_set_ubm =>
                        ubm_index_r <= cmd_payload(4 downto 0);
                     when op_int_cancel =>
                        int_pending <= '0';
                     when others =>
                        null;
                  end case;
               end if;
            else
               cmd_ack <= '0';
            end if;


            -- ---- guest accesses, one event per access ----
            if rd_ip = '1' and rd_ip_d = '0' then
               cnt_iprd <= cnt_iprd + 1;
               act_r <= not act_r;
               ev_flag <= '1';
            end if;

            if wr_ip = '1' and wr_ip_d = '0' then
               cnt_ipwr <= cnt_ipwr + 1;
               sa_r <= (others => '0');
               int_pending <= '0';
               ev_flag <= '1';
            end if;

            if wr_sa = '1' then
               if bus_control_datob = '0' then
                  saw_r <= bus_dato;
               elsif bus_addr(0) = '0' then
                  saw_r(7 downto 0) <= bus_dato(7 downto 0);
               else
                  saw_r(15 downto 8) <= bus_dato(15 downto 8);
               end if;
               if wr_sa_d = '0' then
                  cnt_sawr <= cnt_sawr + 1;
                  ev_flag <= '1';
               end if;
            end if;

         end if;

         gray_word <= bin2gray(cnt_init) & bin2gray(cnt_sawr) & bin2gray(cnt_ipwr) & bin2gray(cnt_iprd);
         gnt_gray <= bin2gray(cnt_gnt);

         if have_mscp = 1 then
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

         else
            if axi_awready = '0' and s_axi_awvalid = '1' and s_axi_wvalid = '1' and axi_bvalid = '0' then
               axi_awready <= '1';
               axi_wready  <= '1';
               if s_axi_awaddr(15 downto 5) = "00000000000" and s_axi_awaddr(4 downto 2) = "100" then   -- 0x10 CMD
                  if cmd_req = '0' and cmd_ack_s(1) = '0' then
                     cmd_op      <= s_axi_wdata(19 downto 16);
                     cmd_payload <= s_axi_wdata(15 downto 0);
                     cmd_req     <= '1';
                  else
                     cmd_overrun <= cmd_overrun + 1;
                  end if;
               end if;
               axi_bvalid <= '1';
            else
               axi_awready <= '0';
               axi_wready  <= '0';
               if axi_bvalid = '1' and s_axi_bready = '1' then
                  axi_bvalid <= '0';
               end if;
            end if;

            if axi_arready = '0' and s_axi_arvalid = '1' and axi_rvalid = '0' then
               axi_arready <= '1';
               case s_axi_araddr(4 downto 2) is
                  when "000" => axi_rdata <= x"0000" & sa_sync2;
                  when "001" => axi_rdata <= x"0000" & saw_sync2;
                  when "010" => axi_rdata <= cnt_sync2;
                  when "011" =>
                     axi_rdata <= gnt_sync2 & cmd_overrun & x"00" & x"0"
                        & (cmd_req or cmd_ack_s(1)) & '0' & fl_sync2(1) & fl_sync2(0);
                  when "101" => axi_rdata <= hb_sync2;
                  when "110" =>
                     axi_rdata <= (others => '0');
                     axi_rdata(21 downto 0) <= ubm_sync2(21 downto 0);
                     axi_rdata(24) <= ubm_sync2(22);
                  when "111" => axi_rdata <= x"00000" & "000" & vec_sync2;
                  when others => axi_rdata <= (others => '0');
               end case;
               if s_axi_araddr(15 downto 5) /= "00000000000" then
                  axi_rdata <= (others => '0');
               end if;
               axi_rvalid <= '1';
            else
               axi_arready <= '0';
               if axi_rvalid = '1' and s_axi_rready = '1' then
                  axi_rvalid <= '0';
               end if;
            end if;

            cmd_ack_s <= cmd_ack_s(0) & cmd_ack;
            if cmd_ack_s(1) = '1' then
               cmd_req <= '0';
            end if;

            sa_sync1  <= sa_r;          sa_sync2  <= sa_sync1;
            saw_sync1 <= saw_r;         saw_sync2 <= saw_sync1;
            cnt_sync1 <= gray_word;     cnt_sync2 <= cnt_sync1;
            gnt_sync1 <= gnt_gray;      gnt_sync2 <= gnt_sync1;
            fl_sync1  <= int_pending & ev_flag;
            fl_sync2  <= fl_sync1;
            hb_sync1  <= heartbeat_ctr; hb_sync2  <= hb_sync1;
            ubm_sync1 <= ubm_latch;     ubm_sync2 <= ubm_sync1;
            vec_sync1 <= vec_r;         vec_sync2 <= vec_sync1;

         end if;
      end if;
   end process;

end implementation;

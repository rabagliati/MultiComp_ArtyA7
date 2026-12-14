-- This file is copyright by Grant Searle 2014
-- You are free to use this file in your own projects but must never charge for it nor use it without
-- acknowledgement.
-- Please ask permission from Grant Searle before republishing elsewhere.
-- If you use this file or any part of it, please add an acknowledgement to myself and
-- a link back to my main web site http://searle.hostei.com/grant/
-- and to the "multicomp" page at http://searle.hostei.com/grant/Multicomp/index.html
--
-- Please check on the above web pages to see if there are any updates before using this file.
-- If for some reason the page is no longer available, please search for "Grant Searle"
-- on the internet to see if I have moved to another web hosting service.
--
-- Grant Searle
-- eMail address available on my main web page link above.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity MicrocomputerZ80CPM is
    generic (
                -- 50MHz master input clock:
                -- Baud Increment
                -- 115200 2416
                -- 38400 805
                -- 19200 403
                -- 9600 201
                -- 4800 101
                -- 2400 50
                baud_increment : integer := 2416
            );

    port(
            CLK100MHZ		: in std_logic;

            uart_rx			: in std_logic;
            uart_tx			: out std_logic;

            sdCS			: out std_logic;
            sdMOSI			: out std_logic;
            sdMISO			: in std_logic;
            sdSCLK			: out std_logic;

	    sw				: in std_logic_vector(3 downto 0);
	    btn				: in std_logic_vector(3 downto 0);
	    led				: out std_logic_vector(3 downto 0);

	    rgb0			: out std_logic_vector(2 downto 0);
	    rgb1			: out std_logic_vector(2 downto 0);
	    rgb2			: out std_logic_vector(2 downto 0);
	    rgb3			: out std_logic_vector(2 downto 0);
            ck_scl                      : out std_logic;

	    address			: out std_logic_vector(15 downto 0);
	    data			: out std_logic_vector(7 downto 0);
            N_RESET	   		: in std_logic
        );
end MicrocomputerZ80CPM;

architecture struct of MicrocomputerZ80CPM is

    signal reset_counter : unsigned(15 downto 0) := (others => '0');
    signal reset_n_internal : std_logic := '0';  -- Active low internal reset

	signal n_WR						: std_logic;
	signal n_RD						: std_logic;
	signal cpuAddress				: std_logic_vector(15 downto 0);
	signal cpuDataOut				: std_logic_vector(7 downto 0);
	signal cpuDataIn				: std_logic_vector(7 downto 0);

	signal basRomData				: std_logic_vector(7 downto 0);
	signal internalRam1DataOut		: std_logic_vector(7 downto 0);
	signal internalRam2DataOut		: std_logic_vector(7 downto 0);
	signal interface1DataOut		: std_logic_vector(7 downto 0);
	signal interface2DataOut		: std_logic_vector(7 downto 0);
	signal sdCardDataOut			: std_logic_vector(7 downto 0);

	signal n_memWR					: std_logic :='1';
	signal n_memRD 					: std_logic :='1';

	signal n_ioWR					: std_logic :='1';
	signal n_ioRD 					: std_logic :='1';
	
	signal n_MREQ					: std_logic :='1';
	signal n_IORQ					: std_logic :='1';	

	signal n_int1					: std_logic :='1';	
	signal n_int2					: std_logic :='1';	
	
	signal n_externalRamCS			: std_logic :='1';
	signal n_internalRam1CS			: std_logic :='1';
	signal n_internalRam2CS			: std_logic :='1';
	signal n_switchesCS			: std_logic :='1';
	signal n_basRomCS				: std_logic :='1';
	signal n_interface1CS			: std_logic :='1';
	signal n_interface2CS			: std_logic :='1';
	signal n_sdCardCS				: std_logic :='1';

    signal serialClkCount           : unsigned(15 downto 0);
	signal cpuClkCount				: unsigned(5 downto 0);
	signal sdClkCount				: unsigned(5 downto 0); 	
	signal cpuClock					: std_logic;
	signal serialClock				: std_logic;
	signal sdClock					: std_logic;

	signal ram1_wren                : std_logic; -- added andyr
        signal io1_nwr                  : std_logic;
        signal io1_nrd                  : std_logic;
        signal sd1_nwr                  : std_logic;
        signal sd1_nrd                  : std_logic;
        signal uart_tx_s                : std_logic;

	--CPM
	signal n_RomActive 				: std_logic := '0';

        -- LEDs
        signal red                      : std_logic_vector(3 downto 0);
        signal green                    : std_logic_vector(3 downto 0);
        signal blue                     : std_logic_vector(3 downto 0);
        signal pwm_cnt     : unsigned(7 downto 0) := (others => '0');
        signal ch_enable   : std_logic_vector(0 to 11) := (others => '0'); -- Maps to $90..$9B
        signal pwm_on      : std_logic;

        signal switchesDataOut : std_logic_vector(7 downto 0);

	signal clk         : std_logic;
	signal reset       : std_logic;


begin
    process(CLK100MHZ) begin
        if rising_edge(CLK100MHZ) then
            clk <= not clk;
        end if;
    end process;

    address <= cpuAddress(15 downto 0);
    reset <= not N_RESET;
    data(0) <= not n_interface1CS;
    data(1) <= not n_sdCardCS;
    data(2) <= not n_ioWR;
    data(3) <= not n_ioRD;
    led(0) <= not n_interface1CS;
    led(1) <= not n_sdCardCS;
    -- led(2) <= not n_ioWR;
    -- led(3) <= not n_ioRD;
    -- data(4) <= CLK100MHZ;

	--CPM
	-- Disable ROM if out 38. Re-enable when (asynchronous) reset pressed
	process (n_ioWR, N_RESET) begin
		if (N_RESET = '0') then
			n_RomActive <= '0';
		elsif (rising_edge(n_ioWR)) then
			if cpuAddress(7 downto 0) = "00111000" then -- $38
				n_RomActive <= '1';
			end if;
		end if;
	end process;

process(clk)
begin
	if rising_edge(clk) then
		if N_RESET = '0' then
			reset_counter <= (others => '0');
			reset_n_internal <= '0';
		else
			if reset_counter /= unsigned'(X"FFFF") then
				reset_counter <= reset_counter + 1;
				reset_n_internal <= '0';
			else
				reset_n_internal <= '1';
			end if;
		end if;
	end if;
end process;

-- ____________________________________________________________________________________
-- CPU CHOICE GOES HERE

cpu1 : entity work.t80s
generic map(mode => 1, t2write => 1, iowait => 0)
port map(
	reset_n => reset_n_internal,
	clk_n => cpuClock,
	wait_n => '1',
	int_n => '1',
	nmi_n => '1',
	busrq_n => '1',
	mreq_n => n_MREQ,
	iorq_n => n_IORQ,
	rd_n => n_RD,
	wr_n => n_WR,
	a => cpuAddress,
	di => cpuDataIn,
	do => cpuDataOut
);
-- ____________________________________________________________________________________
-- ROM GOES HERE	

rom1 : entity work.Z80_CPM_BASIC_ROM
port map(
	address => cpuAddress(12 downto 0),
	clock => clk,
	q => basRomData
);

-- ____________________________________________________________________________________
-- RAM GOES HERE

ram1_wren <= not(n_memWR or n_internalRam1CS); -- added andyr

ram1: entity work.InternalRam64K
port map
(
	address => cpuAddress(15 downto 0),
	clock => clk,
	data => cpuDataOut,
	wren => ram1_wren,
	q => internalRam1DataOut
);

-- ____________________________________________________________________________________
-- INPUT/OUTPUT DEVICES GO HERE	


io1_nwr <= n_interface1CS or n_ioWR;
io1_nrd <= n_interface1CS or n_ioRD;

ck_scl <= uart_tx_s;
uart_tx <= uart_tx_s;

io1 : entity work.bufferedUART
port map(
	clk => clk,
	n_wr => io1_nwr,
	n_rd => io1_nrd,
	n_int => n_int1,
	regSel => cpuAddress(0),
	dataIn => cpuDataOut,
	dataOut => interface1DataOut,
	rxClock => serialClock,
	txClock => serialClock,
	rxd => uart_rx,
	txd => uart_tx_s,
	n_cts => '0',  -- Connect CTS signal
	n_dcd => '0'
);

    sd1_nwr <= n_sdCardCS or n_ioWR;
    sd1_nrd <= n_sdCardCS or n_ioRD;

    sd1 : entity work.sd_controller
    port map(
        sdCS => sdCS,
        sdMOSI => sdMOSI,
        sdMISO => sdMISO,
        sdSCLK => sdSCLK,
        n_wr => sd1_nwr,
        n_rd => sd1_nrd,
        n_reset => reset_n_internal,
        dataIn => cpuDataOut,
        dataOut => sdCardDataOut,
        regAddr => cpuAddress(2 downto 0),
        driveLED => led(3),
        clk => clk
    );

        -- RGB LEDs
        -- Free-running 8-bit PWM counter (at ~1 kHz with a 250 kHz tick or ~390 Hz at 100 MHz / 256)
        pwm_cnt_proc : process(clk, reset_n_internal)
        begin
            if reset_n_internal = '0' then
                pwm_cnt <= (others => '0');
            elsif rising_edge(clk) then
                pwm_cnt <= pwm_cnt + 1;
            end if;
        end process pwm_cnt_proc;

        pwm_on <= '1' when (pwm_cnt < 32) else '0';

        -- I/O write decoder for $90..$9B (channel enable)
        io_pwm_proc : process(clk, reset_n_internal)
            variable idx : integer;
        begin
            if reset_n_internal = '0' then
                ch_enable <= (others => '0');
            elsif rising_edge(clk) then
                if n_ioWR = '0' then
                    if unsigned(cpuAddress(7 downto 0)) >= x"90" and unsigned(cpuAddress(7 downto 0)) <= x"9B" then
                        idx := to_integer(unsigned(cpuAddress(7 downto 0)) - x"90");
                        ch_enable(idx) <= cpuDataOut(0);
                    end if;
                end if;
            end if;
        end process io_pwm_proc;

        -- Drive LED channels with PWM modulation
        -- Index map: 0..3 = LED0..3 Red ($90..$93), 4..7 = Green ($94..$97), 8..11 = Blue ($98..$9B)
        rgb0(0) <= pwm_on when ch_enable(0) = '1' else '0';
        rgb1(0) <= pwm_on when ch_enable(1) = '1' else '0';
        rgb2(0) <= pwm_on when ch_enable(2) = '1' else '0';
        rgb3(0) <= pwm_on when ch_enable(3) = '1' else '0';
        rgb0(1) <= pwm_on when ch_enable(4) = '1' else '0';
        rgb1(1) <= pwm_on when ch_enable(5) = '1' else '0';
        rgb2(1) <= pwm_on when ch_enable(6) = '1' else '0';
        rgb3(1) <= pwm_on when ch_enable(7) = '1' else '0';
        rgb0(2) <= pwm_on when ch_enable(8) = '1' else '0';
        rgb1(2) <= pwm_on when ch_enable(9) = '1' else '0';
        rgb2(2) <= pwm_on when ch_enable(10) = '1' else '0';
        rgb3(2) <= pwm_on when ch_enable(11) = '1' else '0';

        -- Pack switches (bits 3..0) and buttons (bits 7..4)
        switchesDataOut <= btn & sw;


-- ____________________________________________________________________________________
-- MEMORY READ/WRITE LOGIC GOES HERE

n_ioWR 	<= n_WR or n_IORQ;
n_memWR <= n_WR or n_MREQ;
n_ioRD 	<= n_RD or n_IORQ;
n_memRD <= n_RD or n_MREQ;

-- ____________________________________________________________________________________
-- CHIP SELECTS GO HERE

n_basRomCS <= '0' when cpuAddress(15 downto 13) = "000" and n_RomActive = '0' else '1'; --8K at bottom of memory
-- 1 byte $38 mapped to ROM disable n_basRomCS above
n_interface1CS <= '0' when cpuAddress(7 downto 2) = "100000" and (n_ioWR='0' or n_ioRD = '0') else '1'; -- 2 Bytes $80-$81
n_interface2CS <= '0' when cpuAddress(7 downto 1) = "1000001" and (n_ioWR='0' or n_ioRD = '0') else '1'; -- 2 Bytes $82-$83
n_sdCardCS <= '0' when cpuAddress(7 downto 3) = "10001" and (n_ioWR='0' or n_ioRD = '0') else '1'; -- 8 Bytes $88-$8F
-- 12 bytes $90-$9B mapped to RGB leds above, output only
n_switchesCS  <= '0' when cpuAddress(7 downto 0) = "10011100"  and (n_ioWR='0' or n_ioRD = '0') else '1'; -- 1 byte $9C
n_internalRam1CS <= not n_basRomCS; -- Full Internal RAM - 64 K

-- ____________________________________________________________________________________
-- BUS ISOLATION GOES HERE

    -- CPU data input mux needs to be written like this:
    cpuDataIn <= interface1DataOut when (n_interface1CS = '0') else
                 x"FF" when (n_interface2CS = '0') else
                 switchesDataOut when (n_switchesCS = '0') else
                 sdCardDataOut when (n_sdCardCS = '0') else
                 basRomData when (n_basRomCS = '0') else
                 internalRam1DataOut when (n_internalRam1CS = '0') else
                 x"FF";
-- ____________________________________________________________________________________
-- SYSTEM CLOCKS GO HERE


-- SUB-CIRCUIT CLOCK SIGNALS 
serialClock <= serialClkCount(15);
--sdClock <= clk;

process (clk)
begin
	if rising_edge(clk) then

		if cpuClkCount < 4 then -- 4 = 10MHz, 3 = 12.5MHz, 2=16.6MHz, 1=25MHz
			cpuClkCount <= cpuClkCount + 1;
		else
			cpuClkCount <= (others=>'0');
		end if;
		
		if cpuClkCount < 2 then -- 2 when 10MHz, 2 when 12.5MHz, 2 when 16.6MHz, 1 when 25MHz
			cpuClock <= '0';
		else
			cpuClock <= '1';
		end if; 

		if sdClkCount < 16 then -- 5MHz
			sdClkCount <= sdClkCount + 1;
		else
			sdClkCount <= (others=>'0');
		end if;

		sdClock <= sdClkCount (3); -- divide by 8 = 6.25 Mhz
		--usbCS <= sdClkCount (4);
		--usbMOSI <= sdClkCount (3);
		--usbSCLK <= sdClkCount (2);

		-- Serial clock DDS
		serialClkCount <= serialClkCount + baud_increment;
	end if;
end process;

end;

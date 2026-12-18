//============================================================================
//  Macintosh Plus
//
//  Port to MiSTer
//  Copyright (C) 2017-2019 Sorgelig
//
//  This program is free software; you can redistribute it and/or modify it
//  under the terms of the GNU General Public License as published by the Free
//  Software Foundation; either version 2 of the License, or (at your option)
//  any later version.
//
//  This program is distributed in the hope that it will be useful, but WITHOUT
//  ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
//  FITNESS FOR A PARTICULAR PURPOSE.  See the GNU General Public License for
//  more details.
//
//  You should have received a copy of the GNU General Public License along
//  with this program; if not, write to the Free Software Foundation, Inc.,
//  51 Franklin Street, Fifth Floor, Boston, MA 02110-1301 USA.
//============================================================================

// SDRAM region map: RAM, boot ROMs, floppy image staging
`include "rtl/sdram_map.vh"

module emu
(
	`include "sys/emu_ports.vh"
);

assign ADC_BUS  = 'Z;
assign USER_OUT = '1;

assign {DDRAM_CLK, DDRAM_BURSTCNT, DDRAM_ADDR, DDRAM_DIN, DDRAM_BE, DDRAM_RD, DDRAM_WE} = 0; 
assign {SD_SCK, SD_MOSI, SD_CS} = 'Z;

assign LED_USER  = dio_download || ldr_int_busy || ldr_ext_busy || wr_int_busy || wr_ext_busy || (disk_act ^ |diskMotor);
assign LED_DISK  = 0;
assign LED_POWER = 0;
assign BUTTONS   = 0;
assign VGA_SCALER= 0;
assign VGA_DISABLE = 0;
assign HDMI_FREEZE = 0;
assign HDMI_BLACKOUT = 0;
assign HDMI_BOB_DEINT = 0;

wire [1:0] ar = status[8:7];
video_freak video_freak
(
	.*,
	.VGA_DE_IN(VGA_DE),
	.VGA_DE(),

	.ARX((!ar) ? 12'd256 : (ar - 1'd1)),
	.ARY((!ar) ? 12'd171 : 12'd0),
	.CROP_SIZE(0),
	.CROP_OFF(0),
	.SCALE(status[12:11])
);

`include "build_id.v" 
localparam CONF_STR = {
	"MACPLUS;UART115200;",
	"-;",
	"S2,DSKIM*DC*MO*,Internal floppy;",
	"S3,DSKIM*DC*MO*,External floppy;",
	"O6,Floppy Write,Off,On;",
	"-;",
	// D0: greyed out on a model with no SCSI bus (status_menumask bit 0)
	"D0SC0,IMGVHDHDA,HDD (SCSI ID 6);",
	"D0SC1,IMGVHDHDA,HDD (SCSI ID 5);",
	"D0SC4,ISOTO*CUEBINCHD,CD-ROM (SCSI ID 3);",
	// Apple HD20 on the external floppy port, a hard disk image like SCSI
	"SC5,IMGVHDHDA,HD20;",
	"-;",
	// three bits for six models, in menu order; menu_model maps them to the
	// mac_model codes. Model, CPU, Memory and the SE FDHD drive bay wait for
	// Apply and reset; Speed applies live
	"O13,Model,Plus,SE,SE FDHD,128K,512K,512Ke;",
	"ODE,CPU,68000,68010,68020;",
	"D1O4,Memory,1MB,4MB;",
	"O5,Speed,8MHz,16MHz;",
	"-;",

	// Each page's items follow its header: with all pages expanded, Main
	// lists items in CONF_STR order.
	"P1,Audio & Video;",
	"P1-;",
	"P1O78,Aspect ratio,Original,Full Screen,[ARC1],[ARC2];",
	"P1OBC,Scale,Normal,V-Integer,Narrower HV-Integer,Wider HV-Integer;",
	"P1-;",
	// index 0 = Full: `status` defaults to zero. Independent of the Mac's own
	// volume, as the drive's knob was
	"D0P1OFG,CD Volume,Full,3/4,1/2,Off;",

	"P2,Advanced;",
	"P2-;",
	"P2F1,ROMBIN,Load ROM;",
	"P2-;",
	// SE FDHD only: where the External floppy slot sits (external port or
	// the upper internal bay)
	"D4P2OST,FDHD Floppy 2,External,Internal,Internal (800K);",
	"P2-;",
	// the 256 PRAM bytes, kept across core loads (PRAM image block below);
	"P2SC6,NVR,PRAM image;",
	// bit 20 has never been used: a momentary option on a bit an old saved
	// config left set would fire at every core load
	"P2RK,Clear PRAM and reset;",
	"P2-;",
	"D0P2OI,CD-ROM drive,Enabled,Disabled;",
	"P2-;",
	// host mouse counts per Mac count: the Plus counts 180/inch, so cpi/180
	// is pixel-exact
	"P2OMP,Mouse Speed,8,9,10,11,12,13,14,15,16,1,2,3,4,5,6,7;",
	"-;",

	//"OA,Serial,Off,On;",
	// shown while a setting waits for the reset (status_menumask bit 2)
	"h2-,Changes pending;",
	"R0,Apply and reset;",
	"v,2;", // [optional] config version 0-99.
	        // If CONF_STR options are changed in incompatible way, then change version number too,
			// so all options will get default values on first start.
	"V,v",`BUILD_DATE
};

wire status_turbo = status[5];

// OSD Mouse Speed index -> host counts per Mac count
reg [4:0] mouse_div;
always @(*) begin
	case (status[25:22])
		4'd0:  mouse_div = 5'd8;   // default: pixel-exact for a ~1440 cpi mouse
		4'd1:  mouse_div = 5'd9;
		4'd2:  mouse_div = 5'd10;
		4'd3:  mouse_div = 5'd11;
		4'd4:  mouse_div = 5'd12;
		4'd5:  mouse_div = 5'd13;
		4'd6:  mouse_div = 5'd14;
		4'd7:  mouse_div = 5'd15;
		4'd8:  mouse_div = 5'd16;
		4'd9:  mouse_div = 5'd1;
		4'd10: mouse_div = 5'd2;
		4'd11: mouse_div = 5'd3;
		4'd12: mouse_div = 5'd4;
		4'd13: mouse_div = 5'd5;
		4'd14: mouse_div = 5'd6;
		4'd15: mouse_div = 5'd7;
	endcase
end

// OSD items unavailable on the selected model; driven beside mac_model below
wire [15:0] status_menumask;

////////////////////   CLOCKS   ///////////////////

wire clk_sys, clk_mem;
wire pll_locked;

pll pll
(
	.refclk(CLK_50M),
	.outclk_0(clk_mem),
	.outclk_1(clk_sys),
	.locked(pll_locked)
);

reg       status_mem;
reg [1:0] status_cpu;
reg [2:0] status_model;
reg [1:0] status_fdhd_drive2;
wire      pram_hold;   // a PRAM image load holds the Mac in reset
reg       n_reset = 0;
always @(posedge clk_sys) begin
	reg [15:0] rst_cnt;

	if (clk8_en_p) begin
		// various sources can reset the mac
		if(~pll_locked || status[0] || buttons[1] || RESET || ~_cpuReset_o || pram_hold || dio_download) begin
			rst_cnt <= '1;
			n_reset <= 0;
		end
		else if(rst_cnt) begin
			rst_cnt    <= rst_cnt - 1'd1;
			status_mem <= status[4];
			status_cpu <= status[14:13];
			status_model <= menu_model;
			status_fdhd_drive2 <= status[29:28];
		end
		else begin
			n_reset <= 1;
		end
	end
end

///////////////////////////////////////////////////

// SCSI targets: index 0/1 the disks at IDs 6/5, index 2 the CD-ROM at ID 3
// (the ncr5380's device order, not the hps_io slot order; see below)
localparam SCSI_DEVS   = 3;
localparam SCSI_CD_DEV = 2;
// VDNUM: slots 0/1 SCSI disks, 2/3 floppies, 4 CD-ROM, 5 the HD20,
// 6 the PRAM image. Slot 7 must stay empty: Main's mount notice uses
// bit 7 as the read-only flag (see MacLC.sv).
localparam VDNUM = 7;

// the status register is controlled by the on screen display (OSD)
wire [31:0] status;

// Menu order -> mac_model code (0 Plus, 1 SE, 2 512K, 3 128K, 4 512Ke,
// 5 SE FDHD)
reg [2:0] menu_model;
always @(*) begin
	case (status[3:1])
		3'd2:    menu_model = 3'd5; // SE FDHD
		3'd4:    menu_model = 3'd2; // 512K
		3'd5:    menu_model = 3'd4; // 512Ke
		default: menu_model = status[3:1];
	endcase
end

wire  [1:0] buttons;
wire [31:0] sd_lba[VDNUM];
wire  [VDNUM-1:0] sd_rd;
wire  [VDNUM-1:0] sd_wr;
wire  [VDNUM-1:0] sd_ack;
// 13 bits: CD-DA frames are 1176 words; 512-byte consumers slice [7:0]
wire           [12:0] sd_buff_addr;
wire signed    [15:0] cd_snd_l, cd_snd_r;   // CD-DA pair, summed in by cd_mix
wire           [15:0] sd_buff_dout;
wire           [15:0] sd_buff_din[VDNUM];
wire                  sd_buff_wr;
wire  [VDNUM-1:0] img_mounted;
wire           [63:0] img_size;
wire                  img_readonly;

// SCSI device index -> hps_io slot: 0 -> 0 (ID 6), 1 -> 1 (ID 5), 2 -> 4
// (CD-ROM, ID 3); slots 2/3 are the floppies
wire [31:0] scsi_sd_lba[SCSI_DEVS];
wire [15:0] scsi_sd_buff_din[SCSI_DEVS];
wire [SCSI_DEVS-1:0] scsi_sd_rd, scsi_sd_wr;
assign sd_lba[0] = scsi_sd_lba[0];
assign sd_lba[1] = scsi_sd_lba[1];
assign sd_lba[4] = scsi_sd_lba[SCSI_CD_DEV];
assign sd_buff_din[0] = scsi_sd_buff_din[0];
assign sd_buff_din[1] = scsi_sd_buff_din[1];
assign sd_buff_din[4] = scsi_sd_buff_din[SCSI_CD_DEV];

// slot 5, the HD20; rtl/dcd.v owns it outright
wire [31:0] dcd_sd_lba;
wire        dcd_sd_rd, dcd_sd_wr;
wire [15:0] dcd_sd_buff_din;
assign sd_lba[5]      = dcd_sd_lba;
assign sd_buff_din[5] = dcd_sd_buff_din;

// CD-ROM drive present; disabled (status[18]) makes the target never answer
wire cd_enable = ~status[18];

// sd_buff_din[2]/[3] are driven by each drive's floppy_sd_writer

wire        ioctl_write;
reg         ioctl_wait = 0;

wire [10:0] ps2_key;
wire [24:0] ps2_mouse;
wire        capslock;

wire [24:0] ioctl_addr;
wire [15:0] ioctl_data;

wire [32:0] TIMESTAMP;

hps_io #(.CONF_STR(CONF_STR), .VDNUM(VDNUM), .WIDE(1)) hps_io
(
	.clk_sys(clk_sys),
	.HPS_BUS(HPS_BUS),

	.buttons(buttons),
	.status(status),
	.status_menumask(status_menumask),

	.sd_lba(sd_lba),
	.sd_rd(sd_rd),
	.sd_wr(sd_wr),
	.sd_ack(sd_ack),

	.sd_buff_addr(sd_buff_addr),
	.sd_buff_dout(sd_buff_dout),
	.sd_buff_din(sd_buff_din),
	.sd_buff_wr(sd_buff_wr),
	
	.img_mounted(img_mounted),
	.img_size(img_size),
	.img_readonly(img_readonly),

	.ioctl_download(dio_download),
	.ioctl_index(dio_index),
	.ioctl_wr(ioctl_write),
	.ioctl_addr(ioctl_addr),
	.ioctl_dout(ioctl_data),
	.ioctl_wait(ioctl_wait),

	.TIMESTAMP(TIMESTAMP),

	.ps2_key(ps2_key),
	.ps2_kbd_led_use(3'b001),
	.ps2_kbd_led_status({2'b00, capslock}),

	.ps2_mouse(ps2_mouse)
);

assign CLK_VIDEO = clk_sys;
assign CE_PIXEL  = clk16_en_p;	// the 15.6672 MHz dot clock, as the SE/30 core

assign VGA_R  = {8{pixelOut}};
assign VGA_G  = {8{pixelOut}};
assign VGA_B  = {8{pixelOut}};
assign VGA_DE = vid_de;
assign VGA_VS = vsync;
assign VGA_HS = hsync;
assign VGA_F1 = 0;
assign VGA_SL = 0;

wire [10:0] audio;

// `audio` is signed and carries a +28,448 pedestal while sound is disabled;
// rtl/cd_mix.v DC-blocks it ahead of the adder so CD audio cannot clip on it

// 48 kHz strobe, where sys/audio_out.sv samples AUDIO_L/R (31.3344 MHz / 653)
reg  [9:0] snd_ce_div = 0;
reg        snd_ce = 0;
always @(posedge clk_sys) begin
	if (snd_ce_div == 10'd652) begin snd_ce_div <= 0; snd_ce <= 1'b1; end
	else                       begin snd_ce_div <= snd_ce_div + 1'd1; snd_ce <= 1'b0; end
end

// the mount gate, latched from actual presence rather than cd_audio's
// disc_audio (which is 0 for a mixed-mode disc)
reg cd_mounted = 0;
always @(posedge clk_sys) begin
	if (img_mounted[4]) cd_mounted <= (img_size != 0);
	if (~cd_enable)     cd_mounted <= 1'b0;   // OSD "CD-ROM Drive: Disabled"
end

wire signed [15:0] mix_l, mix_r;
cd_mix cd_mix_inst (
	.clk        ( clk_sys              ),
	.ce         ( snd_ce               ),
	.cd_mounted ( cd_mounted           ),
	.mac_in     ( {audio[10:0], 5'b00000} ),
	.cd_l_in    ( cd_snd_l             ),
	.cd_r_in    ( cd_snd_r             ),
	.cd_vol     ( status[16:15]        ),
	.out_l      ( mix_l                ),
	.out_r      ( mix_r                )
);

assign AUDIO_L = mix_l;
assign AUDIO_R = mix_r;
assign AUDIO_S = 1;
assign AUDIO_MIX = 0;


// ------------------------------ Plus Too Bus Timing ---------------------------------
// for stability and maintainability reasons the whole timing has been simplyfied:
//                00           01             10           11
//    ______ _____________ _____________ _____________ _____________ ___
//    ______X_video_cycle_X__cpu_cycle__X__IO_cycle___X__cpu_cycle__X___
//                        ^      ^    ^                      ^    ^
//                        |      |    |                      |    |
//                      video    | CPU|                      | CPU|
//                       read   write read                  write read



// The model selection becomes hardware straps in one place; see rtl/mac_model.v.
wire [1:0] configROMSize;
wire       scsiPresent;   // 1 = this model has a SCSI bus; see rtl/mac_model.v
wire [1:0] configRAMSize;
wire       machineType;
wire [2:0] romSlot;
wire [14:0] rom_files;
wire custom_rom;
wire       drive800k;
wire       seFDHD;

mac_model mac_model
(
	.model         ( status_model  ),
	.romFiles      ( rom_files     ),
	.customRom     ( custom_rom    ),
	.mem_big       ( status_mem    ),
	.configROMSize ( configROMSize ),
	.scsiPresent   ( scsiPresent   ),
	.configRAMSize ( configRAMSize ),
	.machineType   ( machineType   ),
	.romSlot       ( romSlot       ),
	.drive800k     ( drive800k     ),
	.seFDHD        ( seFDHD        ),
	.ramSoldered   (               )
);

// menu mask from the live status bits, so greying follows the selection
wire menu_scsiPresent;
wire menu_ramSoldered;
wire menu_seFDHD;

mac_model mac_model_menu
(
	.model         ( menu_model        ),
	.romFiles      ( 15'd0             ),
	.customRom     ( 1'b0              ),
	.mem_big       ( 1'b0              ),
	.configROMSize (                   ),
	.scsiPresent   ( menu_scsiPresent  ),
	.configRAMSize (                   ),
	.machineType   (                   ),
	.romSlot       (                   ),
	.drive800k     (                   ),
	.seFDHD        ( menu_seFDHD       ),
	.ramSoldered   ( menu_ramSoldered  )
);

/////////////////////////////  PRAM image  /////////////////////////////
// PRAM persistence, after MacLC.sv. Sector 0 of a .NVR image on slot 6
// holds the 256 XPRAM bytes (the rest of the 512-byte sector is padding).
//   load: when the image mounts. The Mac is held in reset until the load
//         ends, so it boots on the loaded PRAM; an image auto-mounted at
//         core start after the Mac is already up restarts it once.
//   OSD mount while the Mac runs: waits for the next reset, with Changes
//         pending shown meanwhile. The running Mac's PRAM is not saved
//         into the newly mounted file.
//   save: about 2 s after the Mac's last PRAM write, and when the OSD
//         opens.
//   clear (OSD): zero PRAM and the image, then restart the Mac, which
//         finds no $A8 validity byte (nor 'NuMc' in XPRAM) and writes
//         its defaults. The Mac stays in reset until the zeros are saved.
// The sector streams straight to and from the RTC's second RAM port, so
// there is no staging buffer.

localparam VD_PRAM = 6;

wire       pram_ack = sd_ack[VD_PRAM];
reg        pram_sd_rd = 0, pram_sd_wr = 0;
assign     sd_lba[VD_PRAM] = 0;

// RTC host port. A load writes each received word as two bytes on
// consecutive clocks; otherwise the port alternates between the two bytes
// of the word at sd_buff_addr, so sd_buff_din follows the address within
// three clocks (hps_io holds it far longer between words).
reg        pram_ld_we = 0, pram_ld_hi = 0;
reg  [7:0] pram_ld_addr, pram_ld_data, pram_ld_next;
reg        pram_rd_ph = 0, pram_rd_ph_d = 0;
reg  [7:0] pram_rd_lo, pram_rd_hi;
wire [7:0] pram_host_dout;
wire       pram_guest_wr;
wire [7:0] pram_host_addr = pram_ld_we ? pram_ld_addr : {sd_buff_addr[6:0], pram_rd_ph};
assign     sd_buff_din[VD_PRAM] = {pram_rd_hi, pram_rd_lo};

localparam [2:0] P_IDLE = 0, P_LD_RD = 1, P_LD_KICK = 2, P_LD_DAT = 3,
                 P_SV_WR = 4, P_SV_DAT = 5, P_CLR = 6;
reg  [2:0] pram_st = P_IDLE;
reg        pram_ena = 0;            // a loaded image takes saves
reg        pram_dirty = 0;          // the Mac wrote PRAM since the last save
reg        pram_load_pending = 0, pram_save_pending = 0;
reg        pram_mount_deferred = 0; // OSD mount waiting for the next reset
reg        pram_clr_pending = 0, pram_clearing = 0, old_clr = 0;
reg  [7:0] pram_cnt;
reg        old_pack = 0, old_osd = 0, old_pmnt = 0;
reg [25:0] pram_settle = 0;         // save timer, restarts on every write
reg [24:0] osd_recent = 0;          // OSD open, or closed under ~1 s ago
reg [24:0] pram_wd = 0;             // ~1 s watchdog per SD request
reg  [1:0] pram_try = 0;

assign pram_hold = pram_load_pending | pram_clr_pending | pram_clearing |
                   (pram_st == P_LD_RD) |
                   (pram_st == P_LD_KICK) | (pram_st == P_LD_DAT);

always @(posedge clk_sys) begin
	old_pack <= pram_ack;
	old_osd  <= OSD_STATUS;
	old_pmnt <= img_mounted[VD_PRAM];
	old_clr  <= status[20];
	if (status[20] && !old_clr) pram_clr_pending <= 1;

	// read side of the host port
	pram_rd_ph   <= ~pram_rd_ph;
	pram_rd_ph_d <= pram_rd_ph;
	if (pram_rd_ph_d) pram_rd_hi <= pram_host_dout;
	else              pram_rd_lo <= pram_host_dout;

	// load side: low byte on the strobe, high byte the clock after
	pram_ld_we <= 0;
	if ((pram_st == P_LD_RD || pram_st == P_LD_DAT) && pram_ack && sd_buff_wr &&
	    sd_buff_addr < 13'd128) begin
		pram_ld_we   <= 1;
		pram_ld_addr <= {sd_buff_addr[6:0], 1'b0};
		pram_ld_data <= sd_buff_dout[7:0];
		pram_ld_next <= sd_buff_dout[15:8];
		pram_ld_hi   <= 1;
	end
	else if (pram_ld_hi) begin
		pram_ld_we   <= 1;
		pram_ld_addr <= {pram_ld_addr[7:1], 1'b1};
		pram_ld_data <= pram_ld_next;
		pram_ld_hi   <= 0;
	end

	// A file picked in the OSD shows up just after the OSD closes, hence
	// osd_recent.
	if (OSD_STATUS)      osd_recent <= '1;
	else if (osd_recent) osd_recent <= osd_recent - 1'd1;

	if (pram_guest_wr) begin
		pram_dirty  <= 1;
		pram_settle <= 26'd62_668_800;      // 2 s of clk_sys
	end
	else if (pram_settle) begin
		pram_settle <= pram_settle - 1'd1;
		if (pram_settle == 1) pram_save_pending <= 1;
	end
	if (OSD_STATUS && !old_osd) pram_save_pending <= 1;

	if (img_mounted[VD_PRAM] && !old_pmnt) begin
		pram_ena <= 0;
		pram_mount_deferred <= 0;
		pram_save_pending <= 0;
		if (img_size != 0) begin
			if (OSD_STATUS || osd_recent) pram_mount_deferred <= 1;
			else                          pram_load_pending <= 1;
		end
	end
	else if (pram_mount_deferred && !n_reset) begin
		pram_mount_deferred <= 0;
		pram_load_pending <= 1;
	end

	case (pram_st)
	P_IDLE: begin
		pram_clearing <= 0;
		if (pram_clr_pending) begin
			pram_clr_pending <= 0;
			pram_clearing <= 1;
			pram_cnt <= 0;
			pram_st <= P_CLR;
		end
		else if (pram_load_pending) begin
			pram_load_pending <= 0;
			pram_sd_rd <= 1;
			pram_wd <= 0;
			pram_try <= 0;
			pram_st <= P_LD_RD;
		end
		else if (pram_save_pending) begin
			pram_save_pending <= 0;
			if (pram_ena && pram_dirty) begin
				pram_dirty <= 0;            // writes during the save re-dirty
				pram_sd_wr <= 1;
				pram_wd <= 0;
				pram_st <= P_SV_WR;
			end
		end
	end

	P_CLR: begin
		pram_ld_we   <= 1;
		pram_ld_addr <= pram_cnt;
		pram_ld_data <= 0;
		pram_cnt <= pram_cnt + 1'd1;
		if (&pram_cnt) begin
			if (pram_ena) begin
				pram_dirty <= 0;
				pram_sd_wr <= 1;
				pram_wd <= 0;
				pram_st <= P_SV_WR;
			end
			else pram_st <= P_IDLE;
		end
	end

	// The HPS is busiest at core start (ROM, every slot mounting): re-kick
	// an unanswered read up to three times, then boot without the image.
	P_LD_RD:
		if (pram_ack) begin
			pram_sd_rd <= 0;
			pram_wd <= 0;
			pram_st <= P_LD_DAT;
		end
		else if (&pram_wd) begin
			pram_sd_rd <= 0;
			pram_wd <= 0;
			if (pram_try == 3) pram_st <= P_IDLE;
			else begin
				pram_try <= pram_try + 1'd1;
				pram_st <= P_LD_KICK;
			end
		end
		else pram_wd <= pram_wd + 1'd1;
	P_LD_KICK: begin
		pram_sd_rd <= 1;
		pram_st <= P_LD_RD;
	end
	P_LD_DAT:
		if (old_pack && !pram_ack) begin
			pram_ena <= 1;
			pram_dirty <= 0;
			pram_st <= P_IDLE;
		end
		else if (&pram_wd) pram_st <= P_IDLE;
		else pram_wd <= pram_wd + 1'd1;

	P_SV_WR:
		if (pram_ack) begin
			pram_sd_wr <= 0;
			pram_wd <= 0;
			pram_st <= P_SV_DAT;
		end
		else if (&pram_wd) begin
			pram_sd_wr <= 0;
			pram_dirty <= 1;                // retry on the next trigger
			pram_st <= P_IDLE;
		end
		else pram_wd <= pram_wd + 1'd1;
	P_SV_DAT:
		if (old_pack && !pram_ack) pram_st <= P_IDLE;
		else if (&pram_wd) pram_st <= P_IDLE;
		else pram_wd <= pram_wd + 1'd1;

	default: pram_st <= P_IDLE;
	endcase
end

// Bit set = item unavailable, which is what uppercase D reads as.
// Model, CPU, Memory and the SE FDHD drive bay wait for reset; bit 2 shows
// "Changes pending" until the reset latches them, or loads a PRAM image
// mounted from the OSD.
// Speed, CD and the other options apply live.
wire osd_pending = (menu_model    != status_model) |
                   (status[14:13] != status_cpu)   |
                   (status[4]     != status_mem)   |
                   (menu_seFDHD && status[29:28] != status_fdhd_drive2) |
                   pram_mount_deferred;

assign status_menumask = {11'd0, ~menu_seFDHD, 1'b0, osd_pending, menu_ramSoldered, ~menu_scsiPresent};
			  
//
// Serial Ports
//
wire serialOut;
wire serialIn;
wire serialCTS;
wire serialRTS;

/*
assign serialIn = ~status[10] ? 0 : UART_RXD;
assign UART_TXD = serialOut;
assign serialCTS = UART_CTS;
assign UART_RTS = serialRTS;
assign UART_DTR = UART_DSR;
*/

//assign serialIn = ~status[10] ? 0 : UART_RXD;
assign serialIn =  UART_RXD;
assign UART_TXD = serialOut;
//assign UART_RTS = UART_CTS;
assign UART_RTS = serialRTS ;
assign UART_DTR = UART_DSR;

//assign {UART_RTS, UART_TXD, UART_DTR} = 0;
/*
	input         UART_CTS,
	output        UART_RTS,
	input         UART_RXD,
	output        UART_TXD,
	output        UART_DTR,
	input         UART_DSR,
*/


// interconnects
// CPU
wire clk8, _cpuReset, _cpuReset_o, _cpuUDS, _cpuLDS, _cpuRW, _cpuAS;
wire clk8_en_p, clk8_en_n;
wire clk16_en_p, clk16_en_n;
wire _cpuVMA, _cpuVPA, _cpuDTACK;
wire E_rising, E_falling;
wire [2:0] _cpuIPL;
wire [2:0] cpuFC;
wire [7:0] cpuAddrHi;
wire [23:0] cpuAddr;
wire [15:0] cpuDataOut;

// RAM/ROM
wire _romOE;
wire _ramOE, _ramWE;
wire _memoryUDS, _memoryLDS;
wire videoBusControl;
wire dioBusControl;
wire cpuBusControl;
wire [22:0] memoryAddr;
wire [15:0] memoryDataOut;
wire memoryLatch;

// peripherals
wire vid_alt, loadPixels, pixelOut, _hblank, _vblank, vid_de, hsync, vsync;
wire memoryOverlayOn, selectSCSI, selectSCC, selectIWM, selectVIA, selectRAM, selectROM, selectSEOverlay;
wire        scsi_bus_hold; // SCSI pseudo-DMA back-pressure, see ncr5380.sv
wire [15:0] dataControllerDataOut;

// audio
wire snd_alt;
wire loadSound;
wire snd_advance;

// floppy disk image interface
wire dskReadAckInt;
wire [21:0] dskReadAddrInt, dskReadAddrIntImage;
assign dskReadAddrInt = dskReadAddrIntImage + (ldr_int_dc42 ? 22'd84 : 22'd0);
wire dskReadAckExt;
wire [21:0] dskReadAddrExt, dskReadAddrExtImage;
assign dskReadAddrExt = dskReadAddrExtImage + (ldr_ext_dc42 ? 22'd84 : 22'd0);

// floppy image loader (SD-mount -> SDRAM), shared extra-slot-3 port
wire [21:0] ldr_int_wr_addr, ldr_ext_wr_addr;
wire        ldr_int_wr_req,  ldr_ext_wr_req;
wire        ldr_int_wr_ack,  ldr_ext_wr_ack;
wire [15:0] ldr_int_wr_data, ldr_ext_wr_data;
wire        dskLoadWrEn;
wire        dskLoadSelExt;

// floppy write-back (IWM write path -> SDRAM) shares the extra-slot-3 port
// with the loader, which has fixed priority
wire [21:0] wc_int_wr_addr, wc_ext_wr_addr;
wire        wc_int_wr_req,  wc_ext_wr_req;
wire        wc_int_wr_ack,  wc_ext_wr_ack;
wire [15:0] wc_int_wr_data, wc_ext_wr_data;
wire  [1:0] wc_int_wr_ds,   wc_ext_wr_ds;   // byte lanes: MOOF writes single bytes

// commit notice: floppy_sd_writer queues the sector number and fetches the
// block back out of SDRAM at write time, through the extra-slot-3 read port
wire        wc_int_commit_done,   wc_ext_commit_done;
wire [21:0] wc_int_commit_addr,   wc_ext_commit_addr;
wire [21:0] wr_int_fetch_addr, wr_ext_fetch_addr;
wire        wr_int_fetch_req,  wr_ext_fetch_req;
wire        wr_int_fetch_ack,  wr_ext_fetch_ack;
wire        dskLoadRdEn;

// per-side combined loader-or-committer request; the loader has priority
wire [21:0] slot3_int_addr = ldr_int_wr_req ? ldr_int_wr_addr : wc_int_wr_addr;
wire        slot3_int_req  = ldr_int_wr_req | wc_int_wr_req;
wire [15:0] slot3_int_data = ldr_int_wr_req ? ldr_int_wr_data : wc_int_wr_data;
wire  [1:0] slot3_int_ds   = ldr_int_wr_req ? 2'b11           : wc_int_wr_ds;
wire        slot3_int_ack;
assign ldr_int_wr_ack = slot3_int_ack &  ldr_int_wr_req;
assign wc_int_wr_ack  = slot3_int_ack & ~ldr_int_wr_req;

wire [21:0] slot3_ext_addr = ldr_ext_wr_req ? ldr_ext_wr_addr : wc_ext_wr_addr;
wire        slot3_ext_req  = ldr_ext_wr_req | wc_ext_wr_req;
wire [15:0] slot3_ext_data = ldr_ext_wr_req ? ldr_ext_wr_data : wc_ext_wr_data;
wire  [1:0] slot3_ext_ds   = ldr_ext_wr_req ? 2'b11           : wc_ext_wr_ds;
wire        slot3_ext_ack;
assign ldr_ext_wr_ack = slot3_ext_ack &  ldr_ext_wr_req;
assign wc_ext_wr_ack  = slot3_ext_ack & ~ldr_ext_wr_req;

// OSD write-protect toggle (defaults to protected/status[6]=0), ANDed per
// drive with that drive's own latched img_readonly - see floppy_loader.v.
wire wp_int = ~status[6] | ldr_int_readonly;
wire wp_ext = ~status[6] | ldr_ext_readonly;

wire cpu_wait_hold;  // see cpu_wait below

// dtack generation in turbo mode
reg  turbo_dtack_en, cpuBusControl_d;
always @(posedge clk_sys) begin
	if (!_cpuReset) begin
		turbo_dtack_en <= 0;
	end
	else begin
		cpuBusControl_d <= cpuBusControl;
		if (_cpuAS) turbo_dtack_en <= 0;
		if (!_cpuAS & ((!cpuBusControl_d & cpuBusControl) | (!selectROM & !selectRAM))) turbo_dtack_en <= 1;
	end
end

assign      _cpuVPA = (cpuFC == 3'b111) ? 1'b0 : ~(!_cpuAS && cpuAddr[23:21] == 3'b111);
// SCSI back-pressure: scsi_bus_hold stretches a pseudo-DMA access the target
// cannot serve yet (see ncr5380.sv); bounded by the target's io-stall watchdog
assign      _cpuDTACK = ~(!_cpuAS && cpuAddr[23:21] != 3'b111) | (status_turbo & !turbo_dtack_en) | scsi_bus_hold | cpu_wait_hold;

wire        cpu_en_p      = status_turbo ? clk16_en_p : clk8_en_p;
wire        cpu_en_n      = status_turbo ? clk16_en_n : clk8_en_n;

wire        is68000       = status_cpu == 0;

// Real Plus/SE wait states; 68000 at 8 MHz only
cpu_wait cpu_wait
(
	.clk         ( clk_sys                  ),
	.clk8_en_p   ( clk8_en_p                ),
	.authentic   ( !status_turbo && is68000 ),
	.machineType ( machineType              ),
	._vblank     ( _vblank                  ),
	.snd_advance ( snd_advance              ),
	._cpuAS      ( _cpuAS                   ),
	.selectRAM   ( selectRAM                ),
	.selectROM   ( selectROM                ),
	.selectSCSI  ( selectSCSI               ),
	.selectIWM   ( selectIWM                ),
	.selectSCC   ( selectSCC                ),
	.phase       (                          ),
	.display     (                          ),
	.hold        ( cpu_wait_hold            )
);
assign      _cpuReset_o   = is68000 ? fx68_reset_n : tg68_reset_n;
assign      _cpuRW        = is68000 ? fx68_rw : tg68_rw;
assign      _cpuAS        = is68000 ? fx68_as_n : tg68_as_n;
assign      _cpuUDS       = is68000 ? fx68_uds_n : tg68_uds_n;
assign      _cpuLDS       = is68000 ? fx68_lds_n : tg68_lds_n;
assign      E_falling     = is68000 ? fx68_E_falling : tg68_E_falling;
assign      E_rising      = is68000 ? fx68_E_rising : tg68_E_rising;
assign      _cpuVMA       = is68000 ? fx68_vma_n : tg68_vma_n;
assign      cpuFC[0]      = is68000 ? fx68_fc0 : tg68_fc0;
assign      cpuFC[1]      = is68000 ? fx68_fc1 : tg68_fc1;
assign      cpuFC[2]      = is68000 ? fx68_fc2 : tg68_fc2;
assign      cpuAddr[23:1] = is68000 ? fx68_a : tg68_a[23:1];
assign      cpuDataOut    = is68000 ? fx68_dout : tg68_dout;

wire        fx68_rw;
wire        fx68_as_n;
wire        fx68_uds_n;
wire        fx68_lds_n;
wire        fx68_E_falling;
wire        fx68_E_rising;
wire        fx68_vma_n;
wire        fx68_fc0;
wire        fx68_fc1;
wire        fx68_fc2;
wire [15:0] fx68_dout;
wire [23:1] fx68_a;
wire        fx68_reset_n;

fx68k fx68k (
	.clk        ( clk_sys ),
	.extReset   ( !_cpuReset ),
	.pwrUp      ( !_cpuReset ),
	.enPhi1     ( cpu_en_p   ),
	.enPhi2     ( cpu_en_n   ),

	.eRWn       ( fx68_rw ),
	.ASn        ( fx68_as_n ),
	.LDSn       ( fx68_lds_n ),
	.UDSn       ( fx68_uds_n ),
	.E          ( ),
	.E_div      ( status_turbo ),
	.E_PosClkEn ( fx68_E_falling ),
	.E_NegClkEn ( fx68_E_rising ),
	.VMAn       ( fx68_vma_n ),
	.FC0        ( fx68_fc0 ),
	.FC1        ( fx68_fc1 ),
	.FC2        ( fx68_fc2 ),
	.BGn        ( ),
	.oRESETn    ( fx68_reset_n ),
	.oHALTEDn   ( ),
	.DTACKn     ( _cpuDTACK ),
	.VPAn       ( _cpuVPA ),
	.HALTn      ( 1'b1 ),
	.BERRn      ( 1'b1 ),
	.BRn        ( 1'b1 ),
	.BGACKn     ( 1'b1 ),
	.IPL0n      ( _cpuIPL[0] ),
	.IPL1n      ( _cpuIPL[1] ),
	.IPL2n      ( _cpuIPL[2] ),
	.iEdb       ( dataControllerDataOut ),
	.oEdb       ( fx68_dout ),
	.eab        ( fx68_a )
);

wire        tg68_rw;
wire        tg68_as_n;
wire        tg68_uds_n;
wire        tg68_lds_n;
wire        tg68_E_rising;
wire        tg68_E_falling;
wire        tg68_vma_n;
wire        tg68_fc0;
wire        tg68_fc1;
wire        tg68_fc2;
wire [15:0] tg68_dout;
wire [31:0] tg68_a;
wire        tg68_reset_n;

tg68k tg68k (
	.clk        ( clk_sys      ),
	.reset      ( !_cpuReset ),
	.phi1       ( cpu_en_p  ),
	.phi2       ( cpu_en_n  ),
	.cpu        ( {status_cpu[1], |status_cpu} ),

	.dtack_n    ( _cpuDTACK  ),
	.rw_n       ( tg68_rw    ),
	.as_n       ( tg68_as_n  ),
	.uds_n      ( tg68_uds_n ),
	.lds_n      ( tg68_lds_n ),
	.fc         ( { tg68_fc2, tg68_fc1, tg68_fc0 } ),
	.reset_n    ( tg68_reset_n ),

	.E          (  ),
	.E_div      ( status_turbo ),
	.E_PosClkEn ( tg68_E_falling ),
	.E_NegClkEn ( tg68_E_rising  ),
	.vma_n      ( tg68_vma_n ),
	.vpa_n      ( _cpuVPA ),

	.br_n       ( 1'b1    ),
	.bg_n       (  ),
	.bgack_n    ( 1'b1 ),

	.ipl        ( _cpuIPL ),
	.berr       ( 1'b0 ),
	.din        ( dataControllerDataOut ),
	.dout       ( tg68_dout ),
	.addr       ( tg68_a )
);

addrController_top ac0
(
	.clk(clk_sys),
	.clk8(clk8),
	.clk8_en_p(clk8_en_p),
	.clk8_en_n(clk8_en_n),
	.clk16_en_p(clk16_en_p),
	.clk16_en_n(clk16_en_n),
	.cpuAddr(cpuAddr), 
	._cpuUDS(_cpuUDS),
	._cpuLDS(_cpuLDS),
	._cpuRW(_cpuRW),
	._cpuAS(_cpuAS),
	.turbo(status_turbo),
	.configROMSize(configROMSize),
	.scsiPresent(scsiPresent),
	.configRAMSize(configRAMSize), 
	.memoryAddr(memoryAddr),
	.memoryLatch(memoryLatch),
	._memoryUDS(_memoryUDS),
	._memoryLDS(_memoryLDS),
	._romOE(_romOE), 
	._ramOE(_ramOE), 
	._ramWE(_ramWE),
	.videoBusControl(videoBusControl),	
	.dioBusControl(dioBusControl),	
	.cpuBusControl(cpuBusControl),	
	.selectSCSI(selectSCSI),
	.selectSCC(selectSCC),
	.selectIWM(selectIWM),
	.selectVIA(selectVIA),
	.selectRAM(selectRAM),
	.selectROM(selectROM),
	.selectSEOverlay(selectSEOverlay),
	.hsync(hsync), 
	.vsync(vsync),
	._hblank(_hblank),
	._vblank(_vblank),
	.de(vid_de),
	.loadPixels(loadPixels),
	.vid_alt(vid_alt),
	.memoryOverlayOn(memoryOverlayOn),

	.snd_alt(snd_alt),
	.loadSound(loadSound),
	.snd_advance(snd_advance),

	.dskReadAddrInt(dskReadAddrInt),
	.dskReadAckInt(dskReadAckInt),
	.dskReadAddrExt(dskReadAddrExt),
	.dskReadAckExt(dskReadAckExt),

	.dskLoadAddrInt(slot3_int_addr),
	.dskLoadReqInt(slot3_int_req),
	.dskLoadAckInt(slot3_int_ack),
	.dskLoadAddrExt(slot3_ext_addr),
	.dskLoadReqExt(slot3_ext_req),
	.dskLoadAckExt(slot3_ext_ack),
	.dskLoadWrEn(dskLoadWrEn),
	.dskLoadSelExt(dskLoadSelExt),

	.dskFetchAddrInt(wr_int_fetch_addr),
	.dskFetchReqInt(wr_int_fetch_req),
	.dskFetchAckInt(wr_int_fetch_ack),
	.dskFetchAddrExt(wr_ext_fetch_addr),
	.dskFetchReqExt(wr_ext_fetch_req),
	.dskFetchAckExt(wr_ext_fetch_ack),
	.dskLoadRdEn(dskLoadRdEn)
);

wire [1:0] diskEject;
wire [1:0] diskMotor, diskAct;

dataController_top #(.SCSI_DEVS(SCSI_DEVS), .SCSI_CD_DEV(SCSI_CD_DEV)) dc0
(
	.clk32(clk_sys), 
	.clk8_en_p(clk8_en_p),
	.clk8_en_n(clk8_en_n),
	.clk16_en_p(clk16_en_p),
	.clk16_en_n(clk16_en_n),
	.E_rising(E_rising),
	.E_falling(E_falling),
	.machineType(machineType),
	.turbo(status_turbo),
	._systemReset(n_reset),
	._cpuReset(_cpuReset), 
	._cpuIPL(_cpuIPL),
	._cpuUDS(_cpuUDS), 
	._cpuLDS(_cpuLDS), 
	._cpuRW(_cpuRW), 
	._cpuVMA(_cpuVMA),
	.cpuDataIn(cpuDataOut),
	.cpuDataOut(dataControllerDataOut), 	
	.scsi_bus_hold(scsi_bus_hold),
	.cpuAddrRegHi(cpuAddr[12:9]),
	.cpuAddrRegMid(cpuAddr[6:4]),  // for SCSI
	.cpuAddrRegLo(cpuAddr[2:1]),		
	.selectSCSI(selectSCSI),
	.selectSCC(selectSCC),
	.selectIWM(selectIWM),
	.selectVIA(selectVIA),
	.selectSEOverlay(selectSEOverlay),
	.cpuBusControl(cpuBusControl),
	.videoBusControl(videoBusControl),
	.memoryDataOut(memoryDataOut),
	.memoryDataIn(sdram_do),
	.memoryLatch(memoryLatch),

	// peripherals
	.ps2_key(ps2_key), 
	.capslock(capslock),
	.ps2_mouse(ps2_mouse),
	.mouseDiv(mouse_div),
	// serial uart
	.serialIn(serialIn),
	.serialOut(serialOut),
	.serialCTS(serialCTS),
	.serialRTS(serialRTS),

	// rtc unix ticks
	.timestamp(TIMESTAMP),
	.pram_host_we(pram_ld_we),
	.pram_host_addr(pram_host_addr),
	.pram_host_din(pram_ld_data),
	.pram_host_dout(pram_host_dout),
	.pram_guest_wr(pram_guest_wr),

	// video
	._hblank(_hblank),
	._vblank(_vblank), 
	.pixelOut(pixelOut),
	.loadPixels(loadPixels),
	.vid_alt(vid_alt),

	.memoryOverlayOn(memoryOverlayOn),

	.audioOut(audio),
	.snd_alt(snd_alt),
	.loadSound(loadSound),
	.snd_advance(snd_advance),

	// floppy disk interface
	.insertDisk({dsk_ext_ins, dsk_int_ins}),
	.img800k({dsk_ext_ds, dsk_int_ds}),
	.diskTags({ldr_ext_tags, ldr_int_tags}),
	// the drive mechanism, from mac_model
	.drive800k(drive800k),
	// medium sidedness from each floppy_loader
	.mediaSides({ldr_ext_media_ds, ldr_int_media_ds}),
	// MOOF bitstream images (floppy_moof.v)
	.moof({ldr_ext_is_moof, ldr_int_is_moof}),
	// SE FDHD: SWIM and SuperDrives in place of the IWM
	.seFDHD(seFDHD),
	.fdhdDualInternal(status_fdhd_drive2 == 2'd1 || status_fdhd_drive2 == 2'd2),
	.fdhdUpper800k(status_fdhd_drive2 == 2'd2),
	.diskMoofBytes({ext_moof_bytes, int_moof_bytes}),
	.fdhdImageLoaded({dsk_ext_loaded, dsk_int_loaded}),
	.diskMoofPeriod({ldr_ext_moof_period, ldr_int_moof_period}),
	.diskCommitReady({wr_ext_ready, wr_int_ready}),
	.diskMFM({dsk_ext_mfm, dsk_int_mfm}),
	.diskHD({dsk_ext_hd, dsk_int_hd}),
	.diskEject(diskEject),
	.dskReadAddrInt(dskReadAddrIntImage),
	.dskReadAckInt(dskReadAckInt),
	.dskReadAddrExt(dskReadAddrExtImage),
	.dskReadAckExt(dskReadAckExt),
	.diskMotor(diskMotor),
	.diskAct(diskAct),

	.writeProtect({wp_ext, wp_int}),
	.dskWriteAddrInt(wc_int_wr_addr),
	.dskWriteDataInt(wc_int_wr_data),
	.dskWriteDsInt(wc_int_wr_ds),
	.dskWriteReqInt(wc_int_wr_req),
	.dskWriteAckInt(wc_int_wr_ack),
	.dskWriteAddrExt(wc_ext_wr_addr),
	.dskWriteDataExt(wc_ext_wr_data),
	.dskWriteDsExt(wc_ext_wr_ds),
	.dskWriteReqExt(wc_ext_wr_req),
	.dskWriteAckExt(wc_ext_wr_ack),

	.dskCommitDoneInt(wc_int_commit_done),
	.dskCommitAddrInt(wc_int_commit_addr),
	.dskCommitDoneExt(wc_ext_commit_done),
	.dskCommitAddrExt(wc_ext_commit_addr),

	// block device interface for scsi disk
	.img_mounted({img_mounted[4], img_mounted[1:0]}),
	.img_size(img_size[40:9]),
	.cd_enable(cd_enable),
	.io_lba(scsi_sd_lba),
	.io_rd(scsi_sd_rd),
	.io_wr(scsi_sd_wr),
	.io_ack({sd_ack[4], sd_ack[1:0]}),

	.sd_buff_addr(sd_buff_addr[7:0]),
	.sd_buff_addr_hi(sd_buff_addr[12:8]),   // CD whole-frame bursts
	.sd_buff_dout(sd_buff_dout),
	.sd_buff_din(scsi_sd_buff_din),
	.sd_buff_wr(sd_buff_wr),

	// CD-DA pair, summed into the Mac's audio by cd_mix above (DC-blocked first)
	.cd_snd_l(cd_snd_l),
	.cd_snd_r(cd_snd_r),

	// block device interface for the HD20 (slot 5)
	.dcd_sd_lba(dcd_sd_lba),
	.dcd_sd_rd(dcd_sd_rd),
	.dcd_sd_wr(dcd_sd_wr),
	.dcd_sd_ack(sd_ack[5]),
	.dcd_sd_buff_addr(sd_buff_addr[7:0]),
	.dcd_sd_buff_dout(sd_buff_dout),
	.dcd_sd_buff_din(dcd_sd_buff_din),
	.dcd_sd_buff_wr(sd_buff_wr),
	.dcd_img_mounted(img_mounted[5]),
	.dcd_img_size(img_size),
	.dcd_img_readonly(img_readonly)
);

// sd_rd/sd_wr are consumer outputs -> hps_io inputs; the SCSI, floppy and
// HD20 requests are combined into the full VDNUM vectors here.
wire ldr_int_sd_rd, ldr_ext_sd_rd;
wire wr_int_sd_wr,  wr_ext_sd_wr;
assign sd_rd = {pram_sd_rd, dcd_sd_rd, scsi_sd_rd[SCSI_CD_DEV], ldr_ext_sd_rd, ldr_int_sd_rd, scsi_sd_rd[1:0]};
assign sd_wr = {pram_sd_wr, dcd_sd_wr, scsi_sd_wr[SCSI_CD_DEV], wr_ext_sd_wr, wr_int_sd_wr, scsi_sd_wr[1:0]};

// sd_lba is shared per slot: the loader's while it is busy, else the writer's
wire [31:0] ldr_int_sd_lba, ldr_ext_sd_lba;
wire [31:0] wr_int_sd_lba, wr_ext_sd_lba;
assign sd_lba[2] = ldr_int_busy ? ldr_int_sd_lba : wr_int_sd_lba;
assign sd_lba[3] = ldr_ext_busy ? ldr_ext_sd_lba : wr_ext_sd_lba;

wire [15:0] wr_int_sd_buff_din, wr_ext_sd_buff_din;
assign sd_buff_din[2] = wr_int_sd_buff_din;
assign sd_buff_din[3] = wr_ext_sd_buff_din;

// wr_*_busy: a queued or in-flight sd_wr, folded into LED_USER below
wire wr_int_busy, wr_ext_busy;
wire wr_int_ready, wr_ext_ready;
wire [22:0] ldr_int_moof_period, ldr_ext_moof_period;

wire        ldr_int_done, ldr_ext_done;
wire        ldr_int_busy, ldr_ext_busy;
wire [63:0] ldr_int_size, ldr_ext_size;
wire        ldr_int_readonly, ldr_ext_readonly;
wire        ldr_int_media_ds, ldr_ext_media_ds;
wire        ldr_int_is_moof,  ldr_ext_is_moof;
wire        ldr_int_moof_hd,  ldr_ext_moof_hd;
wire        ldr_int_dc42, ldr_ext_dc42, ldr_int_tags, ldr_ext_tags;

floppy_loader ldr_int
(
	.clk_sys(clk_sys),
	.reset(!pll_locked), // power-up only - a Mac "Reset & Apply" must not abort an in-flight mount

	.img_mounted(img_mounted[2]),
	.img_size(img_size),
	.img_readonly(img_readonly),

	.sd_lba(ldr_int_sd_lba),
	.sd_rd(ldr_int_sd_rd),
	.sd_ack(sd_ack[2]),

	.sd_buff_addr(sd_buff_addr[7:0]),
	.sd_buff_dout(sd_buff_dout),
	.sd_buff_wr(sd_buff_wr),

	.wr_addr(ldr_int_wr_addr),
	.wr_data(ldr_int_wr_data),
	.wr_req(ldr_int_wr_req),
	.wr_ack(ldr_int_wr_ack),

	.done(ldr_int_done),
	.loaded_size(ldr_int_size),
	.readonly_latched(ldr_int_readonly),
	.media_ds(ldr_int_media_ds),
	.is_moof(ldr_int_is_moof),
	.is_moof_hd(ldr_int_moof_hd),
	.moof_period(ldr_int_moof_period),
	.is_dc42(ldr_int_dc42),
	.has_tags(ldr_int_tags),
	.busy(ldr_int_busy)
);

floppy_loader ldr_ext
(
	.clk_sys(clk_sys),
	.reset(!pll_locked),

	.img_mounted(img_mounted[3]),
	.img_size(img_size),
	.img_readonly(img_readonly),

	.sd_lba(ldr_ext_sd_lba),
	.sd_rd(ldr_ext_sd_rd),
	.sd_ack(sd_ack[3]),

	.sd_buff_addr(sd_buff_addr[7:0]),
	.sd_buff_dout(sd_buff_dout),
	.sd_buff_wr(sd_buff_wr),

	.wr_addr(ldr_ext_wr_addr),
	.wr_data(ldr_ext_wr_data),
	.wr_req(ldr_ext_wr_req),
	.wr_ack(ldr_ext_wr_ack),

	.done(ldr_ext_done),
	.loaded_size(ldr_ext_size),
	.readonly_latched(ldr_ext_readonly),
	.media_ds(ldr_ext_media_ds),
	.is_moof(ldr_ext_is_moof),
	.is_moof_hd(ldr_ext_moof_hd),
	.moof_period(ldr_ext_moof_period),
	.is_dc42(ldr_ext_dc42),
	.has_tags(ldr_ext_tags),
	.busy(ldr_ext_busy)
);

floppy_sd_writer wr_int
(
	.clk(clk_sys),
	.reset(!pll_locked),

	.img_mounted(img_mounted[2]),

	.commit_done(wc_int_commit_done),
	.commit_ready(wr_int_ready),
	.commit_addr(wc_int_commit_addr),

	.readonly(ldr_int_readonly),
	.loader_busy(ldr_int_busy),
	// image length in 512-byte blocks (1600 for an 800K image)
	.size_blocks(ldr_int_size[22:9]),

	// the block, read back out of SDRAM at write time
	.fetch_addr(wr_int_fetch_addr),
	.fetch_req(wr_int_fetch_req),
	.fetch_ack(wr_int_fetch_ack),
	.fetch_data(sdram_out),

	.sd_lba(wr_int_sd_lba),
	.sd_wr(wr_int_sd_wr),
	.sd_ack(sd_ack[2]),

	.sd_buff_addr(sd_buff_addr[7:0]),
	.sd_buff_din(wr_int_sd_buff_din),

	.busy(wr_int_busy)
);

floppy_sd_writer wr_ext
(
	.clk(clk_sys),
	.reset(!pll_locked),

	.img_mounted(img_mounted[3]),

	.commit_done(wc_ext_commit_done),
	.commit_ready(wr_ext_ready),
	.commit_addr(wc_ext_commit_addr),

	.readonly(ldr_ext_readonly),
	.loader_busy(ldr_ext_busy),
	.size_blocks(ldr_ext_size[22:9]),

	.fetch_addr(wr_ext_fetch_addr),
	.fetch_req(wr_ext_fetch_req),
	.fetch_ack(wr_ext_fetch_ack),
	.fetch_data(sdram_out),

	.sd_lba(wr_ext_sd_lba),
	.sd_wr(wr_ext_sd_wr),
	.sd_ack(sd_ack[3]),

	.sd_buff_addr(sd_buff_addr[7:0]),
	.sd_buff_din(wr_ext_sd_buff_din),

	.busy(wr_ext_busy)
);

// word written into SDRAM when dskLoadWrEn is high; dskLoadSelExt is held
// for the whole grant cycle, the ack pulse comes too late for CAS
wire [15:0] slot3_wr_data = dskLoadSelExt ? slot3_ext_data : slot3_int_data;
wire  [1:0] slot3_wr_ds   = dskLoadSelExt ? slot3_ext_ds   : slot3_int_ds;

reg disk_act;
always @(posedge clk_sys) begin
	integer timeout = 0;

	if(timeout) begin
		timeout <= timeout - 1;
		disk_act <= 1;
	end else begin
		disk_act <= 0;
	end

	if(|diskAct) timeout <= 500000;
end

//////////////////////// DOWNLOADING ///////////////////////////

// include ROM download helper
wire dio_download;
wire [23:0] dio_addr = ioctl_addr[24:1];
wire  [7:0] dio_index;

// bootN.rom goes to slot N, Load ROM to the 1MB slot 4
wire        dio_load_rom = dio_index[5:0] == 6'd1;
wire  [2:0] dio_slot     = dio_load_rom ? 3'd4 : {1'b0, dio_index[7:6]};

wire [20:0] dio_rom_addr  = dio_load_rom ? {2'b10, dio_addr[18:0]}
                                       : {dio_slot, dio_addr[17:0]};
wire [20:0] rom_read_addr = romSlot[2] ? {2'b10, memoryAddr[19:1]}
                                     : {romSlot, memoryAddr[18:1]};

// ROM size comes from the file length. A Load ROM is dropped once the Mac
// runs as another model.
reg [14:0] rom_files_r = 15'd0;
assign rom_files = rom_files_r;
reg        custom_rom_r = 1'b0;
reg  [2:0] custom_model;
assign custom_rom = custom_rom_r;

always @(posedge clk_sys) begin
	reg        old_download = 0;
	reg  [2:0] slot;
	reg [23:0] last_word;
	reg  [2:0] info;

	old_download <= dio_download;

	if (dio_download & ~old_download) begin
		slot <= dio_slot;
		last_word <= 24'd0;
		rom_files_r[dio_slot*3 +: 3] <= 3'd0;
		if (dio_load_rom) custom_rom_r <= 1'b0;
	end

	if (ioctl_write) last_word <= dio_addr;

	if (~dio_download & old_download) begin
		case (last_word)
			24'h007FFF: info = 3'b100;   // 64K
			24'h00FFFF: info = 3'b101;   // 128K
			24'h01FFFF: info = 3'b110;   // 256K
			24'h07FFFF: info = (slot == 3'd4) ? 3'b111 : 3'b000; // 1MB ROM-inator
			default:    info = 3'b000;
		endcase
		rom_files_r[slot*3 +: 3] <= info;
		if (slot == 3'd4) begin
			custom_rom_r <= info[2];
			custom_model <= menu_model;
		end
	end

	if (n_reset && custom_rom_r && status_model != custom_model)
		custom_rom_r <= 1'b0;
end

// good floppy image sizes are 819200 bytes and 409600 bytes; a MOOF image
// of either kind counts by its INFO disk type (the loader's media_ds)
reg dsk_int_ds, dsk_ext_ds;  // 819,200-byte or 800K MOOF image inserted
reg dsk_int_ss, dsk_ext_ss;  // 409,600-byte or 400K MOOF image inserted

// MFM media is available through the SE FDHD's SWIM.
reg dsk_int_mfm, dsk_ext_mfm;
wire dsk_int_loaded = dsk_int_ds || dsk_int_ss || (seFDHD && dsk_int_mfm);
wire dsk_ext_loaded = dsk_ext_ds || dsk_ext_ss || (seFDHD && dsk_ext_mfm);
reg [1:0] floppy_ejected;
wire dsk_int_ins = dsk_int_loaded && !floppy_ejected[0];
wire dsk_ext_ins = dsk_ext_loaded && !floppy_ejected[1];
wire dsk_int_hd = dsk_int_mfm && (ldr_int_moof_hd || ldr_int_size == 64'd1474560);
wire dsk_ext_hd = dsk_ext_mfm && (ldr_ext_moof_hd || ldr_ext_size == 64'd1474560);
wire [22:0] int_moof_bytes = ldr_int_is_moof && dsk_int_loaded ? ldr_int_size[22:0] : 23'd0;
wire [22:0] ext_moof_bytes = ldr_ext_is_moof && dsk_ext_loaded ? ldr_ext_size[22:0] : 23'd0;

// insertDisk goes true only once ldr_*_done fires (the whole image is in
// SDRAM) and drops on eject or remount. Keep the format metadata after
// a guest eject so pending SWIM writes can reach the backing image.
always @(posedge clk_sys) begin
	if (img_mounted[2]) begin
		dsk_int_ds <= 1'b0;
		dsk_int_ss <= 1'b0;
		dsk_int_mfm <= 1'b0;
	end
	else if (ldr_int_done) begin
		dsk_int_ds <= ldr_int_is_moof ? (!ldr_int_moof_hd && ldr_int_media_ds) : (ldr_int_size == 64'd819200);
		dsk_int_ss <= ldr_int_is_moof ? (!ldr_int_moof_hd && !ldr_int_media_ds) : (ldr_int_size == 64'd409600);
		dsk_int_mfm <= ldr_int_is_moof ? ldr_int_moof_hd :
		               (ldr_int_size == 64'd737280 || ldr_int_size == 64'd1474560);
	end

	if (img_mounted[2] || ldr_int_done) floppy_ejected[0] <= 0;
	else if (diskEject[0]) floppy_ejected[0] <= 1;
end	

always @(posedge clk_sys) begin
	if (img_mounted[3]) begin
		dsk_ext_ds <= 1'b0;
		dsk_ext_ss <= 1'b0;
		dsk_ext_mfm <= 1'b0;
	end
	else if (ldr_ext_done) begin
		dsk_ext_ds <= ldr_ext_is_moof ? (!ldr_ext_moof_hd && ldr_ext_media_ds) : (ldr_ext_size == 64'd819200);
		dsk_ext_ss <= ldr_ext_is_moof ? (!ldr_ext_moof_hd && !ldr_ext_media_ds) : (ldr_ext_size == 64'd409600);
		dsk_ext_mfm <= ldr_ext_is_moof ? ldr_ext_moof_hd :
		               (ldr_ext_size == 64'd737280 || ldr_ext_size == 64'd1474560);
	end

	if (img_mounted[3] || ldr_ext_done) floppy_ejected[1] <= 0;
	else if (diskEject[1]) floppy_ejected[1] <= 1;
end

// ROM slots are 512KB apart in the ROM region (rtl/sdram_map.vh)
reg [20:0] dio_a;
reg [15:0] dio_data;
reg        dio_write;

always @(posedge clk_sys) begin
	reg old_cyc = 0;

	if(ioctl_write) begin
		dio_data <= {ioctl_data[7:0], ioctl_data[15:8]};
		dio_a <= dio_rom_addr;
		ioctl_wait <= 1;
	end

	old_cyc <= dioBusControl;
	if(~dioBusControl) dio_write <= ioctl_wait;
	if(old_cyc & ~dioBusControl & dio_write) ioctl_wait <= 0;
end


// sdram used for ram/rom maps directly into 68k address space
wire download_cycle = dio_download && dioBusControl;

////////////////////////// SDRAM /////////////////////////////////

// region bases from rtl/sdram_map.vh
wire dsk_cycle = dskReadAckInt || dskReadAckExt || dskLoadWrEn || dskLoadRdEn;

wire [24:0] sdram_addr = download_cycle ? (`SDRAM_ROM_BASE  + dio_a[20:0])       :
                         ~_romOE        ? (`SDRAM_ROM_BASE  + rom_read_addr)     :
                         dsk_cycle      ? (`SDRAM_DISK_BASE + memoryAddr[22:1])  :
                                          (`SDRAM_RAM_BASE  + memoryAddr[21:1]);

wire [15:0] sdram_din  = download_cycle ? dio_data  : dskLoadWrEn ? slot3_wr_data : memoryDataOut;
wire  [1:0] sdram_ds   = download_cycle ? 2'b11     : dskLoadWrEn ? slot3_wr_ds    : { !_memoryUDS, !_memoryLDS };
wire        sdram_we   = download_cycle ? dio_write : dskLoadWrEn ? 1'b1           : !_ramWE;
wire        sdram_oe   = download_cycle ? 1'b0                  : (!_ramOE || !_romOE || dskReadAckInt || dskReadAckExt || dskLoadRdEn);
wire [15:0] sdram_do   = download_cycle ? 16'hffff : (dskReadAckInt || dskReadAckExt) ? extra_rom_data_demux : sdram_out;

// during rom/disk download ffff is returned so the screen is black during download
// "extra rom" is used to hold the disk image. It's expected to be byte wide and
// we thus need to properly demultiplex the word returned from sdram in that case
wire [15:0] extra_rom_data_demux = memoryAddr[0]? {sdram_out[7:0],sdram_out[7:0]}:{sdram_out[15:8],sdram_out[15:8]};
wire [15:0] sdram_out;

assign SDRAM_CKE = 1;

sdram sdram
(
	// system interface
	.init           ( !pll_locked              ),
	.clk_64         ( clk_mem                  ),
	.clk_8          ( clk8                     ),

	.sd_clk         ( SDRAM_CLK                ),
	.sd_data        ( SDRAM_DQ                 ),
	.sd_addr        ( SDRAM_A                  ),
	.sd_dqm         ( {SDRAM_DQMH, SDRAM_DQML} ),
	.sd_cs          ( SDRAM_nCS                ),
	.sd_ba          ( SDRAM_BA                 ),
	.sd_we          ( SDRAM_nWE                ),
	.sd_ras         ( SDRAM_nRAS               ),
	.sd_cas         ( SDRAM_nCAS               ),

	// cpu/chipset interface
	// Region layout is rtl/sdram_map.vh; boot ROMs start at word $600000.
	.din            ( sdram_din                ),
	.addr           ( sdram_addr               ),
	.ds             ( sdram_ds                 ),
	.we             ( sdram_we                 ),
	.oe             ( sdram_oe                 ),
	.dout           ( sdram_out                )
);

endmodule

// Mount-time floppy image loader: on img_mounted the whole image is streamed
// in via sd_rd, sector by sector, to the SDRAM offsets the read side expects
// (dskReadAddrInt/Ext in addrController_top.v). Each sector is staged in a
// local BRAM, then drained to SDRAM one word at a time through the shared
// extra-slot-3 port. `done` fires only once the whole image is resident.
module floppy_loader
(
	input         clk_sys,
	input         reset,

	input         img_mounted,  // this slot's one-shot mount pulse
	input  [63:0] img_size,     // valid at img_mounted
	input         img_readonly, // valid at img_mounted

	output reg [31:0] sd_lba,
	output reg        sd_rd,
	input              sd_ack,

	input        [7:0] sd_buff_addr,
	input       [15:0] sd_buff_dout,
	input               sd_buff_wr,

	// shared extra-slot-3 SDRAM write port (see addrController_top.v)
	output reg  [21:0] wr_addr, // byte offset within THIS image, word-aligned
	output reg  [15:0] wr_data,
	output reg          wr_req,
	input                wr_ack,

	output reg          done,          // one clk_sys pulse: image now fully resident
	output reg  [63:0]  loaded_size,   // img_size, latched at this slot's own mount
	output reg           readonly_latched,

	// medium sidedness from the volume header, latched with `done`
	output reg          media_ds,

	// the image is a MOOF bitstream (floppy_moof.v plays it), latched with
	// `done`; its INFO write-protect flag also sets readonly_latched
	output reg          is_moof,
	// HD (1.44 MB) MOOF, and its bit cell period from INFO timing
	output reg          is_moof_hd,
	output reg   [22:0] moof_period,
	// a Disk Copy 4.2 image (dc42_header.v): its data fork starts 84 bytes
	// in, and has_tags says a tag fork follows it; latched with `done`
	output reg          is_dc42,
	output reg          has_tags,
	output              busy
);

localparam IDLE         = 3'd0,
           SD_ASSERT    = 3'd1,
           SD_WAIT_ACK  = 3'd2,
           SD_WAIT_DONE = 3'd3,
           DRAIN_FETCH  = 3'd4,
           DRAIN_ASSERT = 3'd5,
           DRAIN_WAIT   = 3'd6,
           DONE_PULSE   = 3'd7;
reg [2:0] state;

assign busy = (state != IDLE);

reg [15:0] buf_mem [0:255];
reg [15:0] buf_rd;
always @(posedge clk_sys) buf_rd <= buf_mem[word_idx];
// byte-swap as the ROM download path does; the read side expects it
wire capture = (state == SD_WAIT_ACK || state == SD_WAIT_DONE) && sd_buff_wr && sd_ack;
always @(posedge clk_sys)
	if (capture) buf_mem[sd_buff_addr] <= {sd_buff_dout[7:0], sd_buff_dout[15:8]};

reg  [7:0] word_idx;   // 0..255 within the current sector
reg [12:0] sector;     // sector index 0..8191
reg [13:0] nsect;      // total sectors, latched at mount

// latch every mount request; one arriving during a drain must not be dropped
reg mount_pending;
reg [63:0] pending_size;
reg pending_readonly;
wire start_mount = state == IDLE && mount_pending && !img_mounted && !sd_ack && !wr_ack;
always @(posedge clk_sys) begin
	if (reset) mount_pending <= 1'b0;
	else if (img_mounted) begin
		mount_pending <= 1'b1;
		pending_size <= img_size;
		pending_readonly <= img_readonly;
	end else if (start_mount) mount_pending <= 1'b0;
end

// medium sniff: volume size from the Master Directory Block in sector 2
// (drNmAlBlks * drAlBlkSiz, MFS and HFS alike); no MDB = double-sided
localparam [15:0] MDB_SIG_MFS = 16'hD2D7;
localparam [15:0] MDB_SIG_HFS = 16'h4244;
// volume size in 512-byte blocks, midway between 800 and 1600
localparam [23:0] SIDEDNESS_THRESHOLD = 24'd1200;

wire [15:0] mdb_word = {sd_buff_dout[7:0], sd_buff_dout[15:8]}; // as staged above
wire        mdb_wr   = capture && sector == 13'd2;
wire dc42_valid, dc42_tags;
wire [7:0] dc42_format;
wire [31:0] dc42_data_bytes;
wire dc42_gcr = dc42_valid && dc42_format <= 8'd1;
wire        sniff_rst = reset || start_mount;

wire [7:0] mdb_idx = sd_buff_addr - (dc42_gcr ? 8'd42 : 8'd0);

reg [15:0] mdb_sig;     // word 0:      drSigWord
reg [15:0] mdb_nalbk;   // word 9:      drNmAlBlks
reg [15:0] mdb_absz_h;  // words 10-11: drAlBlkSiz, big-endian
reg [15:0] mdb_absz_l;
reg        mdb_seen;    // sector 2 went by, so the four words above are this image's

always @(posedge clk_sys) begin
	if (sniff_rst) mdb_seen <= 1'b0;
	else if (mdb_wr) begin
		case (mdb_idx)
		8'd0:  mdb_sig    <= mdb_word;
		8'd9:  mdb_nalbk  <= mdb_word;
		8'd10: mdb_absz_h <= mdb_word;
		8'd11: begin mdb_absz_l <= mdb_word; mdb_seen <= 1'b1; end
		default: ;
		endcase
	end
end

// drAlBlkSiz is a non-zero multiple of 512, well under 64K on a floppy
wire mdb_ok = mdb_seen &&
              ((mdb_sig == MDB_SIG_MFS) || (mdb_sig == MDB_SIG_HFS)) &&
              (mdb_absz_h == 16'd0) && (mdb_absz_l != 16'd0) &&
              (mdb_absz_l[8:0] == 9'd0) && (mdb_nalbk != 16'd0);

// drNmAlBlks * (drAlBlkSiz / 512), shift-add over seven cycles
reg [23:0] vol_blocks;
reg [23:0] mul_cand;
reg  [6:0] mul_mult;
reg  [2:0] mul_step;
reg        mul_busy;

always @(posedge clk_sys) begin
	if (sniff_rst) begin
		mul_busy   <= 1'b0;
		vol_blocks <= 24'd0;
	end
	else if (mdb_wr && mdb_idx == 8'd11) begin
		vol_blocks <= 24'd0;
		mul_cand   <= {8'd0, mdb_nalbk};
		mul_mult   <= mdb_word[15:9];
		mul_step   <= 3'd0;
		mul_busy   <= 1'b1;
	end
	else if (mul_busy) begin
		if (mul_mult[0]) vol_blocks <= vol_blocks + mul_cand;
		mul_cand <= {mul_cand[22:0], 1'b0};
		mul_mult <= {1'b0, mul_mult[6:1]};
		mul_step <= mul_step + 3'd1;
		if (mul_step == 3'd6) mul_busy <= 1'b0;
	end
end

// Disk Copy 4.2 header in sector 0. Words arrive little-endian: the low
// byte is the even file offset.
wire sig_wr = capture && sector == 13'd0;
dc42_header disk_header (
	.clk(clk_sys), .clear(sniff_rst),
	.write_word(sig_wr && sd_buff_addr < 8'd42),
	.word_addr(sd_buff_addr), .word_data(sd_buff_dout), .file_size(loaded_size),
	.valid(dc42_valid), .has_tags(dc42_tags), .disk_format(dc42_format), .data_bytes(dc42_data_bytes)
);

// MOOF sniff, also in sector 0: the 8-byte signature "MOOF" FF 0A 0D 0A,
// then the INFO, TMAP and TRKS chunk IDs at bytes 12, 80 and 248. INFO data
// at byte 20: +0 version, +1 disk type (1 = 400K GCR, 2 = 800K GCR, 3 =
// 1.44 MB MFM), +2 write protected, +4 bit cell timing.
reg [5:0] moof_chunks;
reg [7:0] moof_version, moof_timing;
reg  [3:0] sig_ok;     // one bit per signature word
reg  [7:0] moof_type;
reg        moof_wp;    // INFO write protected: the disk's tab was locked

always @(posedge clk_sys) begin
	if (sniff_rst) begin
		sig_ok <= 0;
		moof_chunks <= 0;
		moof_version <= 0;
		moof_timing <= 0;
	end
	else if (sig_wr) begin
		case (sd_buff_addr)
		8'd0:  sig_ok[0] <= (sd_buff_dout == 16'h4F4D); // "MO"
		8'd1:  sig_ok[1] <= (sd_buff_dout == 16'h464F); // "OF"
		8'd2:  sig_ok[2] <= (sd_buff_dout == 16'h0AFF);
		8'd3:  sig_ok[3] <= (sd_buff_dout == 16'h0A0D);
		8'd6: moof_chunks[0] <= mdb_word == 16'h494e;
		8'd7: moof_chunks[1] <= mdb_word == 16'h464f;
		8'd40: moof_chunks[2] <= mdb_word == 16'h544d;
		8'd41: moof_chunks[3] <= mdb_word == 16'h4150;
		8'd124: moof_chunks[4] <= mdb_word == 16'h5452;
		8'd125: moof_chunks[5] <= mdb_word == 16'h4b53;
		8'd12: moof_timing <= sd_buff_dout[7:0];
		8'd10: begin
			moof_version <= sd_buff_dout[7:0];
			moof_type <= sd_buff_dout[15:8];
		end
		8'd11: moof_wp   <= |sd_buff_dout[7:0]; // byte 22
		default: ;
		endcase
	end
end

wire moof_signature = (sig_ok == 4'hF);
wire moof_seen = moof_signature && (&moof_chunks) && moof_version == 8'd1 &&
                 loaded_size >= 64'd1536 && moof_type >= 8'd1 && moof_type <= 8'd3;
wire moof_hd = moof_seen && moof_type == 8'd3;
wire [7:0] moof_ticks = moof_timing != 0 ? moof_timing : (moof_hd ? 8'd8 : 8'd16);

// published with `done`; double-sided until the medium says otherwise
always @(posedge clk_sys) begin
	if (reset) begin
		media_ds <= 1'b1;
		is_moof  <= 1'b0;
		is_moof_hd <= 1'b0;
		moof_period <= 0;
		is_dc42 <= 1'b0;
		has_tags <= 1'b0;
	end
	else if (state == DONE_PULSE) begin
		is_moof  <= moof_seen;
		is_moof_hd <= moof_hd;
		moof_period <= moof_seen ? moof_ticks * 23'd19584 : 23'd0;
		is_dc42 <= dc42_valid;
		has_tags <= dc42_gcr && dc42_tags;
		media_ds <= moof_seen ? (moof_type != 8'd1) :
		            (!mdb_ok || (vol_blocks > SIDEDNESS_THRESHOLD));
	end
end

always @(posedge clk_sys) begin
	done <= 1'b0; // default; pulsed explicitly below

	if (reset) begin
		state   <= IDLE;
		sd_rd   <= 1'b0;
		wr_req  <= 1'b0;
	end else begin
		case (state)
		IDLE: if (start_mount && pending_size != 0 && pending_size <= 64'h400000) begin
			loaded_size      <= pending_size;
			readonly_latched <= pending_readonly;
			// whole 512-byte blocks, rounding up (a MOOF ends with a
			// META chunk of any length); the slot holds 4 MiB
			nsect            <= pending_size[22:9] + {13'd0, |pending_size[8:0]};
			sector           <= 13'd0;
			state            <= SD_ASSERT;
		end

		SD_ASSERT: begin
			sd_lba <= {19'd0, sector};
			sd_rd  <= 1'b1;
			state  <= SD_WAIT_ACK;
		end

		SD_WAIT_ACK: if (sd_ack) begin
			sd_rd <= 1'b0;
			state <= SD_WAIT_DONE;
		end

		SD_WAIT_DONE: begin
			if (!sd_ack) begin
				sd_rd    <= 1'b0;
				word_idx <= 8'd0;
				state    <= (mount_pending || img_mounted) ? IDLE : DRAIN_FETCH;
			end
		end

		// one cycle for the registered buf_rd to catch up with word_idx
		DRAIN_FETCH: state <= DRAIN_ASSERT;

		DRAIN_ASSERT: if (mount_pending || img_mounted) state <= IDLE;
		else if (!wr_ack) begin
			wr_addr <= {sector, 9'd0} + {word_idx, 1'b0};
			wr_data <= buf_rd;
			wr_req  <= 1'b1;
			state   <= DRAIN_WAIT;
		end

		DRAIN_WAIT: if (wr_ack) begin
			wr_req <= 1'b0;
			if (word_idx == 8'd255) begin
				if ({1'b0, sector} + 14'd1 == nsect) state <= DONE_PULSE;
				else begin
					sector <= sector + 13'd1;
					state  <= SD_ASSERT;
				end
			end else begin
				word_idx <= word_idx + 8'd1;
				state    <= DRAIN_FETCH;
			end
		end

		DONE_PULSE: begin
			done  <= !mount_pending && !img_mounted;
			// a MOOF captured from a locked disk stays locked. DC42 images
			// mount read-only: writeback would need the tag fork and the
			// header checksums kept in step. A MOOF that fails the checks
			// mounts as an empty drive
			if ((moof_seen && moof_wp) || dc42_valid) readonly_latched <= 1'b1;
			if (dc42_valid) loaded_size <= {32'd0, dc42_data_bytes};
			if (moof_signature && !moof_seen) loaded_size <= 64'd0;
			state <= IDLE;
		end

		default: state <= IDLE;
		endcase
	end
end

endmodule

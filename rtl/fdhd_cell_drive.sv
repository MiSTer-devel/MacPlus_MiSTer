// SE/30 drive/image path, adapted to the Plus byte-slot SDRAM interface.
module fdhd_cell_drive (
    input clk, reset_n, c16_en, cep, cen,
    input enbl_n, sel, superdrive, input [3:0] ph,
    input disk_in, image_loaded, img_ds, img_800k, img_tags, img_mfm, img_hd, wprot,
    input [22:0] moof_bytes, moof_period,
    input wrreq_n, wrdata,
    output sense, eject, motor,
    output [21:0] read_addr, input read_ack, input [7:0] read_data,
    output [21:0] write_addr, output [15:0] write_data,
    output write_req, input write_ack,
    output commit_done, output [21:0] commit_addr, input commit_ready
);
    wire [6:0] cyl, trk_cyl;
    wire trk_valid, trk_side, trk_bit, trk_we, trk_wbit;
    wire [17:0] trk_addr, moof_cells, trk_cells;
    wire arc_done, arc_side, arc_whole;
    wire [17:0] arc_start, arc_end;
    wire [15:0] drive_dbg;
    assign motor = drive_dbg[15];
    se30_fdhd drive (
        .clk(clk), .reset_n(reset_n), .c16_en(c16_en),
        .enbl_n(enbl_n), .ph(ph), .sel(sel), .superdrive(superdrive), .sense(sense),
        .disk_in(disk_in), .eject(eject), .hd(img_hd), .wprot(wprot),
        .cyl(cyl), .trk_cyl(trk_cyl), .trk_valid(trk_valid),
        .trk_addr(trk_addr), .trk_side(trk_side), .trk_bit(trk_bit),
        .moof_cells(moof_cells), .moof_period(moof_period),
        .wrreq_n(wrreq_n), .wrdata(wrdata), .trk_we(trk_we), .trk_wbit(trk_wbit),
        .trk_cells(trk_cells), .arc_done(arc_done), .arc_side(arc_side),
        .arc_start(arc_start), .arc_end(arc_end), .arc_whole(arc_whole), .dbg(drive_dbg)
    );
    wire enc_req, enc_ack, enc_idle, hold, dec_bit, ds_eff;
    wire [23:0] enc_addr, moof_addr, sector_addr;
    wire [15:0] enc_data, moof_data, sector_data;
    wire [18:0] dec_addr;
    wire moof_req, sector_req, moof_commit, sector_commit;
    wire [12:0] moof_lba;
    wire [11:0] sector_blk;
// Guest eject stops the mechanism. Finish saving to the backing image
    // until the host replaces it and starts loading the next disk.
    wire media_reset_n = reset_n && image_loaded;
    wire writable = media_reset_n && !wprot;
    wire crc_pending;
    wire image_write_ack = write_ack && writable && !crc_pending;
    se30_flp_encoder #(.BASE(0)) encoder (
        .clk(clk), .reset_n(media_reset_n), .disk_in(image_loaded), .img_ds(ds_eff),
        .img_800k(img_800k), .img_tags(img_tags), .img_mfm(img_mfm), .img_hd(img_hd),
        .moof_bytes(moof_bytes), .moof_cells(moof_cells),
        .cyl(cyl), .trk_cyl(trk_cyl), .trk_valid(trk_valid),
        .trk_addr(trk_addr), .trk_side(trk_side), .trk_bit(trk_bit),
        .trk_we(trk_we), .trk_wbit(trk_wbit), .arc_done(arc_done),
.moof_cancel(!image_loaded || wprot), .moof_wr_req(moof_req),
        .moof_wr_addr(moof_addr), .moof_wr_data(moof_data), .moof_wr_ack(image_write_ack),
        .moof_commit(moof_commit), .moof_lba(moof_lba), .moof_ready(commit_ready),
        .hold(hold), .dec_addr(dec_addr), .dec_bit(dec_bit), .enc_idle(enc_idle),
        .mem_req(enc_req), .mem_addr(enc_addr), .mem_rdata(enc_data), .mem_ack(enc_ack), .dbg()
    );
    se30_flp_decoder #(.BASE(0)) decoder (
.clk(clk), .reset_n(media_reset_n), .disk_in(image_loaded), .loading(!image_loaded),
        .write_ok(!wprot), .img_ds(img_ds), .img_800k(img_800k), .img_tags(img_tags),
        .img_mfm(img_mfm), .img_hd(img_hd), .ds_eff(ds_eff),
        .arc_done(arc_done && moof_bytes == 0), .arc_side(arc_side),
        .arc_start(arc_start), .arc_end(arc_end), .arc_whole(arc_whole), .trk_cells(trk_cells),
        .cyl(cyl), .dec_addr(dec_addr), .dec_bit(dec_bit), .enc_idle(enc_idle), .hold(hold),
        .mem_req(sector_req), .mem_addr(sector_addr), .mem_wdata(sector_data), .mem_ack(image_write_ack),
        .cm_done(sector_commit), .cm_blk(sector_blk), .cm_ready(commit_ready), .dbg()
    );
    // Invalidate the file CRC before persisting the first changed MOOF block.
    // Keep the header change in SDRAM too, so later block-zero saves retain it.
    reg [2:0] crc_state;
    reg crc_cleared;
    assign crc_pending = moof_bytes != 0 && !crc_cleared;
    always @(posedge clk) begin
        if (!writable) begin
            crc_state <= 0;
            crc_cleared <= 0;
        end else case (crc_state)
            0: if (moof_req && !wprot) crc_state <= 1;
            1: if (write_ack) crc_state <= 2;
            2: if (!write_ack) crc_state <= 3;
            3: if (write_ack) crc_state <= 4;
            4: if (!write_ack) crc_state <= 5;
            5: if (commit_ready) begin
                crc_cleared <= 1;
                crc_state <= 6;
            end
            default: crc_state <= 6;
        endcase
    end
    assign write_req = writable && (crc_pending ? (crc_state == 1 || crc_state == 3) :
                                                  (moof_req || sector_req));
    assign write_addr = crc_pending ? (crc_state == 3 ? 22'd10 : 22'd8) :
                       {(moof_req ? moof_addr[20:0] : sector_addr[20:0]), 1'b0};
    assign write_data = crc_pending ? 16'd0 : (moof_req ? moof_data : sector_data);
    assign commit_done = writable && (crc_pending ? (crc_state == 5 && commit_ready) :
                                                    (moof_commit || sector_commit));
    assign commit_addr = crc_pending ? 22'd0 :
                         {(moof_commit ? moof_lba : {1'b0, sector_blk}), 9'b0};

    // The old drive captures a byte on cep after a slot sampled on cen.
    // Hold each address across that complete slot, then combine big-endian bytes.
    reg slot_ack;
    always @(posedge clk) if (cen) slot_ack <= read_ack;
    reg [2:0] state;
    reg [21:0] byte_addr;
    reg [15:0] word_data;
    assign read_addr = byte_addr;
    assign enc_data = word_data;
    assign enc_ack = state == 4;
    always @(posedge clk) begin
        if (!media_reset_n) begin
            state <= 0;
            byte_addr <= 0;
            word_data <= 0;
        end else case (state)
            0: if (enc_req && !read_ack && !slot_ack) begin
                byte_addr <= {enc_addr[20:0], 1'b0};
                state <= 1;
            end
            1: if (cep && slot_ack) begin
                word_data[15:8] <= read_data;
                state <= 2;
            end
            2: if (!read_ack && !slot_ack) begin
                byte_addr <= byte_addr + 1'b1;
                state <= 3;
            end
            3: if (cep && slot_ack) begin
                word_data[7:0] <= read_data;
                state <= 4;
            end
            4: if (!enc_req) state <= 0;
            default: state <= 0;
        endcase
    end
endmodule

// Disk Copy 4.2 stores sector data after its 84-byte header, then optional tags.
module dc42_header (
    input             clk,
    input             clear,
    input             write_word,
    input       [7:0] word_addr,
    input      [15:0] word_data,   // HPS order: even byte in the low lane
    input      [63:0] file_size,
    output            valid,
    output            has_tags,
    output      [7:0] disk_format,
    output     [31:0] data_bytes
);

reg name_ok, magic_ok;
reg [31:0] data_size, tag_size;
reg [7:0] format_byte;
wire [15:0] be_word = {word_data[7:0], word_data[15:8]};

always @(posedge clk) begin
    if (clear) begin
        name_ok <= 0;
        magic_ok <= 0;
        data_size <= 0;
        tag_size <= 0;
        format_byte <= 0;
    end
    if (write_word) begin
        case (word_addr)
            8'd0:  name_ok <= word_data[7:0] <= 8'd63;
            8'd32: data_size[31:16] <= be_word;
            8'd33: data_size[15:0] <= be_word;
            8'd34: tag_size[31:16] <= be_word;
            8'd35: tag_size[15:0] <= be_word;
            8'd40: format_byte <= word_data[7:0];
            8'd41: magic_ok <= word_data == 16'h0001;
            default: ;
        endcase
    end
end

wire [31:0] expected_data = format_byte == 8'd0 ? 32'd409600 :
                            format_byte == 8'd1 ? 32'd819200 :
                            format_byte == 8'd2 ? 32'd737280 : 32'd1474560;
wire tags_match = (format_byte == 8'd0 && tag_size == 32'd9600) ||
                  (format_byte == 8'd1 && tag_size == 32'd19200);
assign valid = name_ok && magic_ok && format_byte <= 8'd3 &&
               data_size == expected_data && (tag_size == 0 || tags_match) &&
               file_size == 64'd84 + {32'd0, data_size} + {32'd0, tag_size};
assign has_tags = valid && tags_match;
assign disk_format = format_byte;
assign data_bytes = data_size;

endmodule

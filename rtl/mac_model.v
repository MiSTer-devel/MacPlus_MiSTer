//
// mac_model.v -- OSD model selection to hardware straps.
// machineType is Plus-vs-SE, not a model index; pre-Plus models want 0.
//
module mac_model
(
	// Latched at reset by MacPlus.sv; the model cannot change mid-run.
	input      [2:0] model,
	input            mem_big,       // OSD Memory, Plus/SE only: 0 = 1MB, 1 = 4MB
	// What each ROM slot holds, 3 bits per slot (0-3 the bootN.rom files,
	// 4 the OSD Load ROM): {loaded, size code as configROMSize}. The ROM
	// size follows the file, as it follows the chips on a real board.
	input     [14:0] romFiles,
	input            customRom,     // run slot 4 in place of the stock ROM

	output reg [1:0] configROMSize, // 0 = 64K, 1 = 128K, 2 = 256K, 3 = 1 MiB ROM-inator
	output reg [1:0] configRAMSize, // 0 = 128K, 1 = 512K, 2 = 1MB, 3 = 4MB
	output reg       machineType,   // 0 = Plus-like, 1 = SE
	output reg [2:0] romSlot,       // SDRAM ROM slot to read
	output reg       drive800k,     // 1 = drive can use 800K double-sided media
	// 1 = RAM soldered down and mem_big ignored; greys the OSD Memory option
	output reg       ramSoldered,
	// 1 = SCSI bus present; clear makes the ROM mirror at A17 = 1 (no-SCSI test)
	output reg       scsiPresent,
	output wire      seFDHD
);

	// model 0 must be the Plus: `status` defaults to zero
	localparam [2:0] MODEL_PLUS  = 3'd0;
	localparam [2:0] MODEL_SE    = 3'd1;
	localparam [2:0] MODEL_512K  = 3'd2;
	localparam [2:0] MODEL_128K  = 3'd3;
	localparam [2:0] MODEL_512KE = 3'd4;
	localparam [2:0] MODEL_SE_FDHD = 3'd5;

	// slot numbers as Main_MiSTer packs them in ioctl_index[7:6]
	localparam [1:0] ROM_SLOT_PLUS = 2'd0; // releases/boot0.rom, 128K
	localparam [1:0] ROM_SLOT_SE   = 2'd1; // releases/boot1.rom, 256K
	localparam [1:0] ROM_SLOT_64K  = 2'd2; // releases/boot2.rom, 64K

	localparam [1:0] ROM_SLOT_FDHD = 2'd3; // boot3.rom, 256K
	// OSD Load ROM: replaces the running model's ROM until the model changes
	localparam [2:0] ROM_SLOT_LOAD = 3'd4;

	// the model's stock ROM, before romFiles has its say
	reg [1:0] romSize;
	reg [1:0] stockSlot;

	assign seFDHD = model == MODEL_SE_FDHD;

	always @(*) begin
		case (model)
			MODEL_SE, MODEL_SE_FDHD: begin
				romSize       = 2'b10;                    // 256K
				configRAMSize = mem_big ? 2'b11 : 2'b10;  // 4MB / 1MB
				machineType   = 1'b1;
				stockSlot     = seFDHD ? ROM_SLOT_FDHD : ROM_SLOT_SE;
				drive800k     = 1'b1;
				scsiPresent   = 1'b1;
				ramSoldered   = 1'b0;                     // SIMM sockets
			end

			// The 512K and 128K run the 64K ROM in slot 2, have no SCSI, and
			// drive a single-sided mechanism.
			MODEL_512K: begin
				romSize       = 2'b00;                    // 64K, releases/boot2.rom
				configRAMSize = 2'b01;                    // 512K, soldered
				machineType   = 1'b0;
				stockSlot     = ROM_SLOT_64K;
				drive800k     = 1'b0;
				scsiPresent   = 1'b0;
				ramSoldered   = 1'b1;
			end

			MODEL_128K: begin
				romSize       = 2'b00;                    // 64K, releases/boot2.rom
				configRAMSize = 2'b00;                    // 128K, soldered
				machineType   = 1'b0;
				stockSlot     = ROM_SLOT_64K;
				drive800k     = 1'b0;
				scsiPresent   = 1'b0;
				ramSoldered   = 1'b1;
			end

			// A 512Ke is a Plus with 512K soldered in and no SCSI.
			MODEL_512KE: begin
				romSize       = 2'b01;                    // same 128K ROM as the Plus
				configRAMSize = 2'b01;                    // 512K, soldered
				machineType   = 1'b0;
				stockSlot     = ROM_SLOT_PLUS;
				drive800k     = 1'b1;
				scsiPresent   = 1'b0;   // the whole point of the model
				ramSoldered   = 1'b1;
			end

			// MODEL_PLUS, and every reserved encoding
			default: begin
				romSize       = 2'b01;                    // 128K, releases/boot0.rom
				configRAMSize = mem_big ? 2'b11 : 2'b10;  // 4MB / 1MB
				machineType   = 1'b0;
				stockSlot     = ROM_SLOT_PLUS;
				drive800k     = 1'b1;
				scsiPresent   = 1'b1;
				ramSoldered   = 1'b0;                     // SIMM sockets
			end
		endcase
	end

	// The ROM follows the file, within what the board's sockets hold: the
	// Plus-family boards (128K, 512K, 512Ke, Plus) take a 64K or 128K pair,
	// the SE boards a 256K pair. A file of any other size is not something
	// the board could run, so the model keeps its stock size (or, for a Load
	// ROM, the file is not used at all).
	function sizeFits(input [2:0] file, input se);
		sizeFits = file[2] && (se ? file[1:0] == 2'b10 : file[1] == 1'b0);
	endfunction

	wire [2:0] customFile = romFiles[14:12];
	// The ROM-inator replaces the Plus-family sockets with a 1 MiB board.
	wire       rominator  = !machineType && customFile == 3'b111;
	wire       useCustom  = customRom && (rominator || sizeFits(customFile, machineType));
	wire [2:0] stockFile  = romFiles[stockSlot*3 +: 3];

	always @(*) begin
		if (useCustom) begin
			romSlot       = ROM_SLOT_LOAD;
			configROMSize = customFile[1:0];
		end
		else begin
			romSlot       = {1'b0, stockSlot};
			configROMSize = sizeFits(stockFile, machineType) ? stockFile[1:0]
			                                                 : romSize;
		end
	end

endmodule

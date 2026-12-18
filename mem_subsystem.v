`timescale 1ns / 1ps

module mem_subsystem #(
    parameter integer B         = 16,
    parameter integer N         = 32,
    parameter integer MEM_DEPTH = 21 * 52,
    parameter integer SAMP_W    = $clog2(N),
    parameter integer ADDR_W    = $clog2(MEM_DEPTH)
)(
    input  wire                     clk,
    input  wire                     busy,
    input  wire                     stream_en,
    input  wire                     dem_wr_en,
    input  wire                     meas_wr_en,
    input  wire [ADDR_W-1:0]        wr_addr,
    input  wire signed [B-1:0]      wr_data,
    input  wire [ADDR_W-1:0]        bram_rd_addr,
    input  wire [SAMP_W-1:0]        samp_idx,
    output reg  signed [B-1:0]      dem_s1,
    output reg  signed [B-1:0]      meas_s1
);

    (* ram_style = "block" *)
    reg signed [B-1:0] dem_bram [0:MEM_DEPTH-1];
    reg signed [B-1:0] meas_reg [0:N-1];

    always @(posedge clk) begin
        if (dem_wr_en && !busy)
            dem_bram[wr_addr] <= wr_data;
        if (stream_en)
            dem_s1 <= dem_bram[bram_rd_addr];
    end

    always @(posedge clk) begin
        if (meas_wr_en && !busy)
            meas_reg[wr_addr[SAMP_W-1:0]] <= wr_data;
        if (stream_en)
            meas_s1 <= meas_reg[samp_idx];
    end

endmodule

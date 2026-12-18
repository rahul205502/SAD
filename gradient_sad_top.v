`timescale 1ns / 1ps

module gradient_sad_top #(
    parameter integer B          = 16,
    parameter integer N          = 32,
    parameter integer W          = 10,
    parameter integer GRID_ROWS  = 2 * W + 1,
    parameter integer GRID_COLS  = 2 * W + N,
    parameter integer CAND_COLS  = 2 * W + 1,
    parameter integer MEM_DEPTH  = GRID_ROWS * GRID_COLS,
    parameter integer ACC_WIDTH  = B + 1 + $clog2(N - 1),
    parameter integer OFF_WIDTH  = $clog2(W + 1) + 1,
    parameter integer MIN_RELIEF = 32
)(
    input  wire                         clk,
    input  wire                         rst_n,
    input  wire                         dem_wr_en,
    input  wire                         meas_wr_en,
    input  wire [$clog2(MEM_DEPTH)-1:0] wr_addr,
    input  wire signed [B-1:0]          wr_data,
    input  wire                         start,
    output wire                         busy,
    output wire                         done,
    output wire signed [OFF_WIDTH-1:0]  best_dy,
    output wire signed [OFF_WIDTH-1:0]  best_dx,
    output wire [ACC_WIDTH-1:0]         best_sad,
    output wire [1:0]                   conf_level,
    output wire                         ambiguous_flag
);

    localparam integer ROW_W  = $clog2(GRID_ROWS);
    localparam integer COL_W  = $clog2(CAND_COLS);
    localparam integer SAMP_W = $clog2(N);
    localparam integer ADDR_W = $clog2(MEM_DEPTH);

    wire                 start_clear = start && !busy;
    wire                 stream_en;
    wire                 finish_pulse;
    wire [ADDR_W-1:0]    bram_rd_addr;
    wire [SAMP_W-1:0]    samp_idx;

    wire signed [B-1:0]  dem_s1, meas_s1;
    wire                 s1_valid, s1_first, s1_last;
    wire [ROW_W-1:0]     s1_row;
    wire [COL_W-1:0]     s1_col;

    wire                 s2_valid;
    wire                 s3_valid;
    wire [ROW_W-1:0]     s3_row;
    wire [COL_W-1:0]     s3_col;
    wire [ACC_WIDTH-1:0] s3_sad;
    wire [ACC_WIDTH-1:0] meas_relief_acc;

    addr_ctrl_fsm #(
        .N         (N),
        .W         (W),
        .GRID_ROWS (GRID_ROWS),
        .CAND_COLS (CAND_COLS),
        .MEM_DEPTH (MEM_DEPTH),
        .ROW_W     (ROW_W),
        .COL_W     (COL_W),
        .SAMP_W    (SAMP_W),
        .ADDR_W    (ADDR_W)
    ) u_ctrl (
        .clk          (clk),
        .rst_n        (rst_n),
        .start        (start),
        .s2_valid     (s2_valid),
        .s3_valid     (s3_valid),
        .busy         (busy),
        .finish_pulse (finish_pulse),
        .stream_en    (stream_en),
        .bram_rd_addr (bram_rd_addr),
        .samp_idx     (samp_idx),
        .s1_valid     (s1_valid),
        .s1_first     (s1_first),
        .s1_last      (s1_last),
        .s1_row       (s1_row),
        .s1_col       (s1_col)
    );

    mem_subsystem #(
        .B         (B),
        .N         (N),
        .MEM_DEPTH (MEM_DEPTH),
        .SAMP_W    (SAMP_W),
        .ADDR_W    (ADDR_W)
    ) u_mem (
        .clk          (clk),
        .busy         (busy),
        .stream_en    (stream_en),
        .dem_wr_en    (dem_wr_en),
        .meas_wr_en   (meas_wr_en),
        .wr_addr      (wr_addr),
        .wr_data      (wr_data),
        .bram_rd_addr (bram_rd_addr),
        .samp_idx     (samp_idx),
        .dem_s1       (dem_s1),
        .meas_s1      (meas_s1)
    );

    grad_sad_datapath #(
        .B         (B),
        .ROW_W     (ROW_W),
        .COL_W     (COL_W),
        .ACC_WIDTH (ACC_WIDTH)
    ) u_datapath (
        .clk             (clk),
        .rst_n           (rst_n),
        .start_clear     (start_clear),
        .dem_s1          (dem_s1),
        .meas_s1         (meas_s1),
        .s1_valid        (s1_valid),
        .s1_first        (s1_first),
        .s1_last         (s1_last),
        .s1_row          (s1_row),
        .s1_col          (s1_col),
        .s2_valid        (s2_valid),
        .s3_valid        (s3_valid),
        .s3_row          (s3_row),
        .s3_col          (s3_col),
        .s3_sad          (s3_sad),
        .meas_relief_acc (meas_relief_acc)
    );

    min_confidence #(
        .W          (W),
        .ROW_W      (ROW_W),
        .COL_W      (COL_W),
        .ACC_WIDTH  (ACC_WIDTH),
        .OFF_WIDTH  (OFF_WIDTH),
        .MIN_RELIEF (MIN_RELIEF)
    ) u_min_conf (
        .clk             (clk),
        .rst_n           (rst_n),
        .start_clear     (start_clear),
        .finish_pulse    (finish_pulse),
        .s3_valid        (s3_valid),
        .s3_row          (s3_row),
        .s3_col          (s3_col),
        .s3_sad          (s3_sad),
        .meas_relief_acc (meas_relief_acc),
        .done            (done),
        .best_dy         (best_dy),
        .best_dx         (best_dx),
        .best_sad        (best_sad),
        .conf_level      (conf_level),
        .ambiguous_flag  (ambiguous_flag)
    );

endmodule

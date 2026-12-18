`timescale 1ns / 1ps

module min_confidence #(
    parameter integer W          = 10,
    parameter integer ROW_W      = 5,
    parameter integer COL_W      = 5,
    parameter integer ACC_WIDTH  = 22,
    parameter integer OFF_WIDTH  = 5,
    parameter integer MIN_RELIEF = 32
)(
    input  wire                         clk,
    input  wire                         rst_n,
    input  wire                         start_clear,
    input  wire                         finish_pulse,
    input  wire                         s3_valid,
    input  wire [ROW_W-1:0]             s3_row,
    input  wire [COL_W-1:0]             s3_col,
    input  wire [ACC_WIDTH-1:0]         s3_sad,
    input  wire [ACC_WIDTH-1:0]         meas_relief_acc,
    output reg                          done,
    output reg  signed [OFF_WIDTH-1:0]  best_dy,
    output reg  signed [OFF_WIDTH-1:0]  best_dx,
    output reg  [ACC_WIDTH-1:0]         best_sad,
    output reg  [1:0]                   conf_level,
    output reg                          ambiguous_flag
);

    localparam [ACC_WIDTH-1:0]  MIN_RELIEF_U = MIN_RELIEF;
    localparam signed [ROW_W:0] W_SIGNED     = W;

    reg [ACC_WIDTH-1:0] second_best_sad;
    reg [15:0]          tie_count;

    wire signed [ROW_W:0] curr_dy_full = $signed({1'b0, s3_row}) - W_SIGNED;
    wire signed [COL_W:0] curr_dx_full = $signed({1'b0, s3_col}) - W_SIGNED;
    wire [ACC_WIDTH-1:0]  sad_margin   = second_best_sad - best_sad;
    wire                  flat_or_tied = (tie_count != 16'd1) || (meas_relief_acc < MIN_RELIEF_U);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            done            <= 1'b0;
            best_sad        <= {ACC_WIDTH{1'b1}};
            second_best_sad <= {ACC_WIDTH{1'b1}};
            best_dy         <= {OFF_WIDTH{1'b0}};
            best_dx         <= {OFF_WIDTH{1'b0}};
            tie_count       <= 16'd0;
            conf_level      <= 2'b00;
            ambiguous_flag  <= 1'b0;
        end else begin
            done <= 1'b0;

            if (start_clear) begin
                best_sad        <= {ACC_WIDTH{1'b1}};
                second_best_sad <= {ACC_WIDTH{1'b1}};
                tie_count       <= 16'd0;
                conf_level      <= 2'b00;
                ambiguous_flag  <= 1'b0;
            end

            if (s3_valid) begin
                if (s3_sad < best_sad) begin
                    second_best_sad <= best_sad;
                    best_sad        <= s3_sad;
                    best_dy         <= curr_dy_full[OFF_WIDTH-1:0];
                    best_dx         <= curr_dx_full[OFF_WIDTH-1:0];
                    tie_count       <= 16'd1;
                end else if (s3_sad == best_sad) begin
                    tie_count       <= tie_count + 16'd1;
                    second_best_sad <= s3_sad;
                end else if (s3_sad < second_best_sad) begin
                    second_best_sad <= s3_sad;
                end
            end

            if (finish_pulse) begin
                done           <= 1'b1;
                ambiguous_flag <= flat_or_tied || (sad_margin < (best_sad >> 2));

                if (flat_or_tied)
                    conf_level <= 2'b00;
                else if (sad_margin >= (best_sad >> 1))
                    conf_level <= 2'b11;
                else if (sad_margin >= (best_sad >> 2))
                    conf_level <= 2'b10;
                else
                    conf_level <= 2'b01;
            end
        end
    end

endmodule

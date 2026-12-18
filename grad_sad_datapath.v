`timescale 1ns / 1ps

module grad_sad_datapath #(
    parameter integer B         = 16,
    parameter integer ROW_W     = 5,
    parameter integer COL_W     = 5,
    parameter integer ACC_WIDTH = 22
)(
    input  wire                     clk,
    input  wire                     rst_n,
    input  wire                     start_clear,
    input  wire signed [B-1:0]      dem_s1,
    input  wire signed [B-1:0]      meas_s1,
    input  wire                     s1_valid,
    input  wire                     s1_first,
    input  wire                     s1_last,
    input  wire [ROW_W-1:0]         s1_row,
    input  wire [COL_W-1:0]         s1_col,
    output reg                      s2_valid,
    output reg                      s3_valid,
    output reg  [ROW_W-1:0]         s3_row,
    output reg  [COL_W-1:0]         s3_col,
    output reg  [ACC_WIDTH-1:0]     s3_sad,
    output reg  [ACC_WIDTH-1:0]     meas_relief_acc
);

    reg signed [B-1:0]  dem_prev, meas_prev;
    reg                 s2_last;
    reg [ROW_W-1:0]     s2_row;
    reg [COL_W-1:0]     s2_col;
    reg [B:0]           s2_abs_err;
    reg [B:0]           s2_meas_abs;
    reg [ACC_WIDTH-1:0] sad_acc;

    // Stage 1 combinational gradient and absolute difference
    wire signed [B:0]   grad_meas     = $signed({meas_s1[B-1], meas_s1}) - $signed({meas_prev[B-1], meas_prev});
    wire signed [B:0]   grad_dem      = $signed({dem_s1[B-1],  dem_s1})  - $signed({dem_prev[B-1],  dem_prev});
    wire signed [B+1:0] grad_diff     = $signed({grad_meas[B], grad_meas}) - $signed({grad_dem[B], grad_dem});
    wire [B+1:0]        abs_diff_full = grad_diff[B+1] ? (~grad_diff + 1'b1) : grad_diff;
    wire [B:0]          abs_grad_meas = grad_meas[B]   ? (~grad_meas + 1'b1) : grad_meas;

    // Stage 2 accumulation
    wire [ACC_WIDTH-1:0] abs_err_ext    = {{(ACC_WIDTH - B - 1){1'b0}}, s2_abs_err};
    wire [ACC_WIDTH-1:0] meas_abs_ext   = {{(ACC_WIDTH - B - 1){1'b0}}, s2_meas_abs};
    wire [ACC_WIDTH-1:0] final_cand_sad = sad_acc + abs_err_ext;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            dem_prev        <= {B{1'b0}};
            meas_prev       <= {B{1'b0}};
            s2_valid        <= 1'b0;
            s2_last         <= 1'b0;
            s2_row          <= {ROW_W{1'b0}};
            s2_col          <= {COL_W{1'b0}};
            s2_abs_err      <= {(B+1){1'b0}};
            s2_meas_abs     <= {(B+1){1'b0}};
            sad_acc         <= {ACC_WIDTH{1'b0}};
            meas_relief_acc <= {ACC_WIDTH{1'b0}};
            s3_valid        <= 1'b0;
            s3_row          <= {ROW_W{1'b0}};
            s3_col          <= {COL_W{1'b0}};
            s3_sad          <= {ACC_WIDTH{1'b0}};
        end else begin
            if (start_clear) begin
                sad_acc         <= {ACC_WIDTH{1'b0}};
                meas_relief_acc <= {ACC_WIDTH{1'b0}};
            end

            // Pipeline Stage 1 -> Stage 2
            if (s1_valid) begin
                dem_prev    <= dem_s1;
                meas_prev   <= meas_s1;
                s2_abs_err  <= abs_diff_full[B:0];
                s2_meas_abs <= abs_grad_meas;
                s2_valid    <= ~s1_first;
                s2_last     <= s1_last;
                s2_row      <= s1_row;
                s2_col      <= s1_col;
            end else begin
                s2_valid <= 1'b0;
                s2_last  <= 1'b0;
            end

            // Pipeline Stage 2 -> Stage 3
            if (s2_valid) begin
                if ((s2_row == {ROW_W{1'b0}}) && (s2_col == {COL_W{1'b0}}))
                    meas_relief_acc <= meas_relief_acc + meas_abs_ext;

                if (s2_last) begin
                    sad_acc  <= {ACC_WIDTH{1'b0}};
                    s3_valid <= 1'b1;
                    s3_sad   <= final_cand_sad;
                    s3_row   <= s2_row;
                    s3_col   <= s2_col;
                end else begin
                    sad_acc  <= final_cand_sad;
                    s3_valid <= 1'b0;
                end
            end else begin
                s3_valid <= 1'b0;
            end
        end
    end

endmodule

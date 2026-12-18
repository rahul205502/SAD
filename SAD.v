`timescale 1ns / 1ps

module gradient_sad #(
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
    output reg                          busy,
    output reg                          done,
    output reg  signed [OFF_WIDTH-1:0]  best_dy,
    output reg  signed [OFF_WIDTH-1:0]  best_dx,
    output reg  [ACC_WIDTH-1:0]         best_sad,
    output reg  [1:0]                   conf_level,
    output reg                          ambiguous_flag
);

    localparam integer ROW_W  = $clog2(GRID_ROWS);
    localparam integer COL_W  = $clog2(CAND_COLS);
    localparam integer SAMP_W = $clog2(N);
    localparam integer ADDR_W = $clog2(MEM_DEPTH);

    localparam [SAMP_W-1:0]    LAST_SAMP    = N - 1;
    localparam [COL_W-1:0]     LAST_COL     = CAND_COLS - 1;
    localparam [ROW_W-1:0]     LAST_ROW     = GRID_ROWS - 1;
    localparam [ADDR_W-1:0]    N_ADDR       = N;
    localparam [ACC_WIDTH-1:0] MIN_RELIEF_U = MIN_RELIEF;
    localparam signed [ROW_W:0] W_SIGNED    = W;

    localparam [1:0] ST_IDLE   = 2'd0,
                     ST_STREAM = 2'd1,
                     ST_FINISH = 2'd2;

    (* ram_style = "block" *)
    reg signed [B-1:0] dem_bram [0:MEM_DEPTH-1];
    reg signed [B-1:0] meas_reg [0:N-1];

    reg [1:0]        state;
    reg [ROW_W-1:0]  row_idx;
    reg [COL_W-1:0]  col_idx;
    reg [SAMP_W-1:0] samp_idx;
    reg [ADDR_W-1:0] cand_base;
    reg [ADDR_W-1:0] bram_rd_addr;

    reg signed [B-1:0] dem_s1, dem_prev;
    reg signed [B-1:0] meas_s1, meas_prev;

    reg              s1_valid, s1_first, s1_last;
    reg [ROW_W-1:0]  s1_row;
    reg [COL_W-1:0]  s1_col;

    reg              s2_valid, s2_last;
    reg [ROW_W-1:0]  s2_row;
    reg [COL_W-1:0]  s2_col;
    reg [B:0]        s2_abs_err;
    reg [B:0]        s2_meas_abs;

    reg [ACC_WIDTH-1:0] sad_acc;
    reg [ACC_WIDTH-1:0] meas_relief_acc;

    reg                 s3_valid;
    reg [ROW_W-1:0]     s3_row;
    reg [COL_W-1:0]     s3_col;
    reg [ACC_WIDTH-1:0] s3_sad;

    reg [ACC_WIDTH-1:0] second_best_sad;
    reg [15:0]          tie_count;

    always @(posedge clk) begin
        if (dem_wr_en && !busy)
            dem_bram[wr_addr] <= wr_data;
        if (state == ST_STREAM)
            dem_s1 <= dem_bram[bram_rd_addr];
    end

    always @(posedge clk) begin
        if (meas_wr_en && !busy)
            meas_reg[wr_addr[SAMP_W-1:0]] <= wr_data;
        if (state == ST_STREAM)
            meas_s1 <= meas_reg[samp_idx];
    end

    wire signed [B:0]   grad_meas     = $signed({meas_s1[B-1], meas_s1}) - $signed({meas_prev[B-1], meas_prev});
    wire signed [B:0]   grad_dem      = $signed({dem_s1[B-1],  dem_s1})  - $signed({dem_prev[B-1],  dem_prev});
    wire signed [B+1:0] grad_diff     = $signed({grad_meas[B], grad_meas}) - $signed({grad_dem[B], grad_dem});
    wire [B+1:0]        abs_diff_full = grad_diff[B+1] ? (~grad_diff + 1'b1) : grad_diff;
    wire [B:0]          abs_grad_meas = grad_meas[B]   ? (~grad_meas + 1'b1) : grad_meas;

    wire [ACC_WIDTH-1:0] abs_err_ext    = {{(ACC_WIDTH - B - 1){1'b0}}, s2_abs_err};
    wire [ACC_WIDTH-1:0] meas_abs_ext   = {{(ACC_WIDTH - B - 1){1'b0}}, s2_meas_abs};
    wire [ACC_WIDTH-1:0] final_cand_sad = sad_acc + abs_err_ext;

    wire signed [ROW_W:0] curr_dy_full = $signed({1'b0, s3_row}) - W_SIGNED;
    wire signed [COL_W:0] curr_dx_full = $signed({1'b0, s3_col}) - W_SIGNED;
    wire [ACC_WIDTH-1:0]  sad_margin   = second_best_sad - best_sad;

    wire flat_or_tied = (tie_count != 16'd1) || (meas_relief_acc < MIN_RELIEF_U);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state           <= ST_IDLE;
            busy            <= 1'b0;
            done            <= 1'b0;
            row_idx         <= {ROW_W{1'b0}};
            col_idx         <= {COL_W{1'b0}};
            samp_idx        <= {SAMP_W{1'b0}};
            cand_base       <= {ADDR_W{1'b0}};
            bram_rd_addr    <= {ADDR_W{1'b0}};
            s1_valid        <= 1'b0;
            s1_first        <= 1'b0;
            s1_last         <= 1'b0;
            s1_row          <= {ROW_W{1'b0}};
            s1_col          <= {COL_W{1'b0}};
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
            best_sad        <= {ACC_WIDTH{1'b1}};
            second_best_sad <= {ACC_WIDTH{1'b1}};
            best_dy         <= {OFF_WIDTH{1'b0}};
            best_dx         <= {OFF_WIDTH{1'b0}};
            tie_count       <= 16'd0;
            conf_level      <= 2'b00;
            ambiguous_flag  <= 1'b0;
        end else begin
            done <= 1'b0;

            case (state)
                ST_IDLE: begin
                    s1_valid <= 1'b0;
                    s1_first <= 1'b0;
                    s1_last  <= 1'b0;
                    if (start) begin
                        state           <= ST_STREAM;
                        busy            <= 1'b1;
                        row_idx         <= {ROW_W{1'b0}};
                        col_idx         <= {COL_W{1'b0}};
                        samp_idx        <= {SAMP_W{1'b0}};
                        cand_base       <= {ADDR_W{1'b0}};
                        bram_rd_addr    <= {ADDR_W{1'b0}};
                        sad_acc         <= {ACC_WIDTH{1'b0}};
                        meas_relief_acc <= {ACC_WIDTH{1'b0}};
                        best_sad        <= {ACC_WIDTH{1'b1}};
                        second_best_sad <= {ACC_WIDTH{1'b1}};
                        tie_count       <= 16'd0;
                        conf_level      <= 2'b00;
                        ambiguous_flag  <= 1'b0;
                    end
                end

                ST_STREAM: begin
                    s1_valid <= 1'b1;
                    s1_first <= (samp_idx == {SAMP_W{1'b0}});
                    s1_last  <= (samp_idx == LAST_SAMP);
                    s1_row   <= row_idx;
                    s1_col   <= col_idx;

                    if (samp_idx == LAST_SAMP) begin
                        samp_idx <= {SAMP_W{1'b0}};
                        if (col_idx == LAST_COL) begin
                            col_idx <= {COL_W{1'b0}};
                            if (row_idx == LAST_ROW) begin
                                state <= ST_FINISH;
                            end else begin
                                row_idx      <= row_idx + 1'b1;
                                cand_base    <= cand_base + N_ADDR;
                                bram_rd_addr <= cand_base + N_ADDR;
                            end
                        end else begin
                            col_idx      <= col_idx + 1'b1;
                            cand_base    <= cand_base + 1'b1;
                            bram_rd_addr <= cand_base + 1'b1;
                        end
                    end else begin
                        samp_idx     <= samp_idx + 1'b1;
                        bram_rd_addr <= bram_rd_addr + 1'b1;
                    end
                end

                ST_FINISH: begin
                    s1_valid <= 1'b0;
                    s1_first <= 1'b0;
                    s1_last  <= 1'b0;

                    if (!s1_valid && !s2_valid && !s3_valid) begin
                        busy           <= 1'b0;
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

                        state <= ST_IDLE;
                    end
                end

                default: state <= ST_IDLE;
            endcase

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
        end
    end

endmodule
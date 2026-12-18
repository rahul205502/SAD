`timescale 1ns / 1ps

module addr_ctrl_fsm #(
    parameter integer N         = 32,
    parameter integer W         = 10,
    parameter integer GRID_ROWS = 2 * W + 1,
    parameter integer CAND_COLS = 2 * W + 1,
    parameter integer MEM_DEPTH = GRID_ROWS * (2 * W + N),
    parameter integer ROW_W     = $clog2(GRID_ROWS),
    parameter integer COL_W     = $clog2(CAND_COLS),
    parameter integer SAMP_W    = $clog2(N),
    parameter integer ADDR_W    = $clog2(MEM_DEPTH)
)(
    input  wire              clk,
    input  wire              rst_n,
    input  wire              start,
    input  wire              s2_valid,
    input  wire              s3_valid,
    output reg               busy,
    output reg               finish_pulse,
    output wire              stream_en,
    output reg  [ADDR_W-1:0] bram_rd_addr,
    output reg  [SAMP_W-1:0] samp_idx,
    output reg               s1_valid,
    output reg               s1_first,
    output reg               s1_last,
    output reg  [ROW_W-1:0]  s1_row,
    output reg  [COL_W-1:0]  s1_col
);

    localparam [SAMP_W-1:0] LAST_SAMP = N - 1;
    localparam [COL_W-1:0]  LAST_COL  = CAND_COLS - 1;
    localparam [ROW_W-1:0]  LAST_ROW  = GRID_ROWS - 1;
    localparam [ADDR_W-1:0] N_ADDR    = N;

    localparam [1:0] ST_IDLE   = 2'd0,
                     ST_STREAM = 2'd1,
                     ST_FINISH = 2'd2;

    reg [1:0]        state;
    reg [ROW_W-1:0]  row_idx;
    reg [COL_W-1:0]  col_idx;
    reg [ADDR_W-1:0] cand_base;

    assign stream_en = (state == ST_STREAM);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state        <= ST_IDLE;
            busy         <= 1'b0;
            finish_pulse <= 1'b0;
            row_idx      <= {ROW_W{1'b0}};
            col_idx      <= {COL_W{1'b0}};
            samp_idx     <= {SAMP_W{1'b0}};
            cand_base    <= {ADDR_W{1'b0}};
            bram_rd_addr <= {ADDR_W{1'b0}};
            s1_valid     <= 1'b0;
            s1_first     <= 1'b0;
            s1_last      <= 1'b0;
            s1_row       <= {ROW_W{1'b0}};
            s1_col       <= {COL_W{1'b0}};
        end else begin
            finish_pulse <= 1'b0;

            case (state)
                ST_IDLE: begin
                    s1_valid <= 1'b0;
                    s1_first <= 1'b0;
                    s1_last  <= 1'b0;
                    if (start) begin
                        state        <= ST_STREAM;
                        busy         <= 1'b1;
                        row_idx      <= {ROW_W{1'b0}};
                        col_idx      <= {COL_W{1'b0}};
                        samp_idx     <= {SAMP_W{1'b0}};
                        cand_base    <= {ADDR_W{1'b0}};
                        bram_rd_addr <= {ADDR_W{1'b0}};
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
                        busy         <= 1'b0;
                        finish_pulse <= 1'b1;
                        state        <= ST_IDLE;
                    end
                end

                default: state <= ST_IDLE;
            endcase
        end
    end

endmodule

`default_nettype none

module smoke (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       ena,
    input  wire [7:0] ui_in,
    input  wire [7:0] uio_in
);
    wire [7:0] uo_out;
    wire [7:0] uio_out;
    wire [7:0] uio_oe;

    tt_um_example dut (
        .ui_in   (ui_in),
        .uo_out  (uo_out),
        .uio_in  (uio_in),
        .uio_out (uio_out),
        .uio_oe  (uio_oe),
        .ena     (ena),
        .clk     (clk),
        .rst_n   (rst_n)
    );

    reg       f_past_valid = 1'b0;
    reg       f_prev_rst_n = 1'b0;
    reg       f_prev_ena   = 1'b0;
    reg [7:0] f_prev_ui    = 8'h00;
    reg [7:0] f_prev_uio_i = 8'h00;
    reg [7:0] f_prev_uo    = 8'h00;
    reg [7:0] f_prev_uio_o = 8'h00;
    reg [7:0] f_prev_uio_e = 8'h00;
    reg [3:0] f_active_cnt = 4'd0;

    always @(posedge clk) begin
        f_past_valid <= 1'b1;
        f_prev_rst_n <= rst_n;
        f_prev_ena   <= ena;
        f_prev_ui    <= ui_in;
        f_prev_uio_i <= uio_in;
        f_prev_uo    <= uo_out;
        f_prev_uio_o <= uio_out;
        f_prev_uio_e <= uio_oe;

        if (!rst_n)
            f_active_cnt <= 4'd0;
        else if (f_active_cnt != 4'hF)
            f_active_cnt <= f_active_cnt + 4'd1;
    end

    // Start in reset on cycle 0 so sequential checks have a clean baseline
    always @(*) begin
        if (!f_past_valid)
            assume (!rst_n);
    end

    // Sized reference and relational helper wires
    wire [8:0] f_full_sum      = {1'b0, ui_in} + {1'b0, uio_in};
    wire [7:0] f_expected_uo   = f_full_sum[7:0];
    wire       f_overflow      = f_full_sum[8];
    wire [7:0] f_recover_uio   = uo_out - ui_in;
    wire [7:0] f_recover_ui    = uo_out - uio_in;

    wire [7:0] f_diff_uo       = uo_out - f_prev_uo;
    wire [7:0] f_diff_ui       = ui_in - f_prev_ui;
    wire [7:0] f_diff_uio      = uio_in - f_prev_uio_i;
    wire [7:0] f_expected_diff = f_diff_ui + f_diff_uio;
    wire [7:0] f_prev_ui_inc   = f_prev_ui + 8'd1;
    wire [7:0] f_prev_uo_inc   = f_prev_uo + 8'd1;

    // Combinational invariants: pin contracts and exact/algebraic sum properties
    always @(*) begin
        // Bidirectional pins must remain inputs and driven low
        assert (uio_oe == 8'h00);
        assert (uio_out == 8'h00);

        // Exact 8-bit modular addition check
        assert (uo_out == f_expected_uo);

        // Additive identities
        if (ui_in == 8'h00)
            assert (uo_out == uio_in);
        if (uio_in == 8'h00)
            assert (uo_out == ui_in);

        // Invertibility in mod-256 arithmetic
        assert (f_recover_uio == uio_in);
        assert (f_recover_ui == ui_in);

        // Overflow characterization: wraparound iff 9-bit sum carries out
        assert (f_overflow == (uo_out < ui_in));
        assert (f_overflow == (uo_out < uio_in));
    end

    // Sequential & multi-cycle relational checks
    always @(posedge clk) begin
        if (f_past_valid) begin
            // Unused bidirectional paths never glitch or change across cycles
            assert (uio_oe == f_prev_uio_e);
            assert (uio_out == f_prev_uio_o);

            // Pure combinational determinism: same data inputs -> same output,
            // even across rst_n or ena transitions
            if ((ui_in == f_prev_ui) && (uio_in == f_prev_uio_i))
                assert (uo_out == f_prev_uo);

            // Cycle-to-cycle linearity (mod 256)
            assert (f_diff_uo == f_expected_diff);

            // Single-step increment monotonicity (with mod-256 wrap)
            if ((ui_in == f_prev_ui_inc) && (uio_in == f_prev_uio_i))
                assert (uo_out == f_prev_uo_inc);
        end

        if (f_past_valid && f_prev_rst_n && rst_n) begin
            // Active-cycle pin safety and sanity
            assert (uio_oe == 8'h00);
            assert (f_active_cnt >= 4'd1);
        end

        // Cover points for interesting reachable behaviors
        cover (rst_n);
        cover (f_past_valid && rst_n && f_overflow && (uo_out != 8'h00));
        cover (f_past_valid && rst_n && (ui_in == 8'd20) && (uio_in == 8'd30) && (uo_out == 8'd50));
        cover (f_past_valid && (f_active_cnt >= 4'd4) && (ui_in == f_prev_ui) && (uio_in == f_prev_uio_i) && (ena != f_prev_ena));
    end
endmodule

`default_nettype wire

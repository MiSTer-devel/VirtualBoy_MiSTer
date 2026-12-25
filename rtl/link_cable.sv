// Virtual Boy link cable on the USERIO port.
//
// The console that gets FCLK from the other one times its frames by it.

module link_cable
(
	input  wire       clk_i,
	input  wire       enable_i,
	input  wire [5:0] user_i,
	output wire [5:0] user_o,

	input  wire       comclk_i,
	input  wire       comcnt_i,
	input  wire       tx_i,
	input  wire       fclk_i,
	output wire       comclk_o,
	output wire       comcnt_o,
	output wire       comcnt_wait_o,
	output wire       rx_o,
	output wire       fclk_o,
	output wire       fclk_valid_o
);
	localparam [5:0] OPEN = 6'b111011;

	reg [5:0]  meta_q     = OPEN;
	reg [5:0]  line_q     = OPEN;
	reg [7:0]  clk_low_q  = 8'd0;
	reg [3:0]  rx_low_q   = 4'd0;
	reg [3:0]  cnt_low_q  = 4'd0;
	reg [15:0] fclk_low_q = 16'd0;
	reg [8:0]  cnt_rise_q = 9'd0;
	reg [20:0] follow_q   = 21'd0;
	reg [25:0] busy_q     = 26'd0;
	reg [13:0] delay_q    = 14'd0;
	reg        tx_q       = 1'b0;
	reg        fclk_q     = 1'b1;

	assign comclk_o      = !(&clk_low_q[7:6]);
	assign comcnt_o      = !(&cnt_low_q);
	assign rx_o          = !(&rx_low_q);
	assign fclk_o        = !(&fclk_low_q);
	assign fclk_valid_o  = |follow_q;
	assign comcnt_wait_o = comcnt_i && (|cnt_rise_q);

	assign user_o = enable_i ? {1'b1, fclk_q, comcnt_i, 1'b1, tx_q, comclk_i} : 6'h3f;

	always @(posedge clk_i) begin
		meta_q <= user_i;
		line_q <= enable_i ? meta_q : OPEN;

		clk_low_q  <= (line_q[0] || !comclk_i) ? 8'd0 : clk_low_q + {7'd0, comclk_o};
		rx_low_q   <= line_q[2] ? 4'd0  : rx_low_q   + {3'd0, rx_o};
		cnt_low_q  <= line_q[3] ? 4'd0  : cnt_low_q  + {3'd0, comcnt_o};
		fclk_low_q <= line_q[5] ? 16'd0 : fclk_low_q + {15'd0, fclk_o};

		if (!comclk_i || !comclk_o) begin
			tx_q   <= tx_i;
			busy_q <= 26'd40_000_000;
		end else if (|busy_q)
			busy_q <= busy_q - 26'd1;
		if (!comcnt_i)
			cnt_rise_q <= 9'h1ff;
		else if (line_q[3])
			cnt_rise_q <= 9'd0;
		else if (|cnt_rise_q)
			cnt_rise_q <= cnt_rise_q - 9'd1;

		if (line_q[5] && !fclk_o)
			follow_q <= 21'd1_600_000;
		else if (fclk_valid_o)
			follow_q <= follow_q - 21'd1;

		if (!fclk_i)
			delay_q <= (|busy_q) ? 14'd0 : 14'd16000;
		else if (|delay_q)
			delay_q <= delay_q - 14'd1;

		fclk_q <= fclk_i && !(|delay_q) && !fclk_valid_o;
	end

endmodule

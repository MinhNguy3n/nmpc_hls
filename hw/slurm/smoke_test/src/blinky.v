// Smallest useful design: a counter driving one output.
module blinky (
    input  wire clk,
    output wire led
);
    reg [26:0] cnt = 27'd0;
    always @(posedge clk) cnt <= cnt + 27'd1;
    assign led = cnt[26];
endmodule

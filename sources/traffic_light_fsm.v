`timescale 1ns / 1ps

module traffic_light_fsm(
    input wire clk,                 // 100 MHz clock
    input wire rst,                 // synchronous reset
    
    // Vehicle counts 
    input wire [7:0] cars_N,
    input wire [7:0] cars_E,
    input wire [7:0] cars_S,
    input wire [7:0] cars_W,

    // Health detecting signals for fail-safe behavior
    input wire sensor_health,
    input wire comm_health,

    // LED outputs per road: 2 - GREEN, 1 - YELLOW, 0 - RED
    output reg [2:0] led_N,
    output reg [2:0] led_E,
    output reg [2:0] led_S,
    output reg [2:0] led_W,

    // Basys3 seven segment interface
    output reg [6:0] seg,
    output reg [3:0] an,
    output reg dp,

    // failsafe mode output
    output reg failsafe_mode
);

    // clk signal
    localparam integer CLK_HZ         = 100_000_000;
    localparam integer ONE_SEC_TICKS  = CLK_HZ;

    // led timings
    localparam [7:0] MIN_GREEN        = 8'd10;
    localparam [7:0] MAX_GREEN        = 8'd60;
    localparam [7:0] YELLOW_TIME      = 8'd5;

    // fail-safe timings
    localparam [7:0] FS_GREEN         = 8'd15;
    localparam [7:0] FS_YELLOW        = 8'd5;

    // fairness aging
    localparam [4:0] AGE_MAX          = 5'd15;

    // fault limit
    localparam [7:0] FAULT_LIMIT_SEC  = 8'd5;

    // states
    localparam [2:0] N_GREEN   = 3'd0;
    localparam [2:0] N_YELLOW  = 3'd1;
    localparam [2:0] E_GREEN   = 3'd2;
    localparam [2:0] E_YELLOW  = 3'd3;
    localparam [2:0] S_GREEN   = 3'd4;
    localparam [2:0] S_YELLOW  = 3'd5;
    localparam [2:0] W_GREEN   = 3'd6;
    localparam [2:0] W_YELLOW  = 3'd7;
    // present state register
    reg [2:0] state;

    reg [26:0] tick_counter;  // counts 100M clocks
    reg        sec_pulse;   // becomes 1 every second
   
    reg [7:0] phase_timer;    // counts remaining seconds of current phase

    reg [7:0] fault_seconds;  // Fault Counter

    // Aging counters for fairness weighting
    reg [4:0] age_N;
    
    reg [4:0] age_E;
    reg [4:0] age_S;
    reg [4:0] age_W;
    
    // overall system health
    wire system_healthy;
    assign system_healthy = sensor_health & comm_health;

    // Weighted demands (vechicle density + fairness aging)
    wire [8:0] score_N;
    wire [8:0] score_E;
    wire [8:0] score_S;
    wire [8:0] score_W;

    assign score_N = {1'b0, cars_N} + {4'd0, age_N};
    assign score_E = {1'b0, cars_E} + {4'd0, age_E};
    assign score_S = {1'b0, cars_S} + {4'd0, age_S};
    assign score_W = {1'b0, cars_W} + {4'd0, age_W};

    reg [1:0] next_dir;               // 0=N, 1=E, 2=S, 3=W
    reg [8:0] max_score;              // Stores the highest score

    // Green Time Allocation
    reg [7:0] alloc_N;
    reg [7:0] alloc_E;
    reg [7:0] alloc_S;
    reg [7:0] alloc_W;

    reg [9:0] total_cars;
    reg [15:0] tmp_time;

    // 7-Segment Display Control
    reg [15:0] seg_scan_counter;    // creates fast switching between digits
    reg seg_digit_sel;       // Chooses which digit to display
    // Digits to Display
    reg [3:0]  tens_digit;
    reg [3:0]  ones_digit;

    // converting numbers into segment elments
    function [6:0] seg7;
        input [3:0] digit;
        begin
            case (digit)
                4'd0: seg7 = 7'b1000000;
                4'd1: seg7 = 7'b1111001;
                4'd2: seg7 = 7'b0100100;
                4'd3: seg7 = 7'b0110000;
                4'd4: seg7 = 7'b0011001;
                4'd5: seg7 = 7'b0010010;
                4'd6: seg7 = 7'b0000010;
                4'd7: seg7 = 7'b1111000;
                4'd8: seg7 = 7'b0000000;
                4'd9: seg7 = 7'b0010000;
                default: seg7 = 7'b1111111;
            endcase
        end
    endfunction


    always @(posedge clk) begin
        if (rst) begin
            state             <= N_GREEN;
            tick_counter      <= 27'd0;
            sec_pulse         <= 1'b0;
            phase_timer       <= MIN_GREEN;

            fault_seconds     <= 8'd0; 
            failsafe_mode     <= 1'b0;

            age_N <= 5'd0;
            age_E <= 5'd0;
            age_S <= 5'd0;
            age_W <= 5'd0;

            led_N <= 3'b100;
            led_E <= 3'b001;
            led_S <= 3'b001;
            led_W <= 3'b001;

            seg          <= 7'b1111111;
            an           <= 4'b1111;
            dp           <= 1'b1;
            seg_scan_counter <= 16'd0;
            seg_digit_sel <= 1'b0;
        end else begin
            // 1-second pulse generator
            if (tick_counter == ONE_SEC_TICKS - 1) begin
                tick_counter <= 27'd0;
                sec_pulse    <= 1'b1;
            end else begin
                tick_counter <= tick_counter + 1'b1;
                sec_pulse    <= 1'b0;
            end

            // Watchdog logic (sampled each second)
            if (sec_pulse) begin
                if (!system_healthy) begin
                    if (fault_seconds < FAULT_LIMIT_SEC) begin
                        fault_seconds <= fault_seconds + 1'b1;
                    end
                end else begin
                    fault_seconds <= 8'd0;
                end

                if (fault_seconds >= FAULT_LIMIT_SEC) begin
                    failsafe_mode <= 1'b1;
                end else if (failsafe_mode && system_healthy) begin
                    failsafe_mode <= 1'b0;
                end
            end

            // Main controller executes at 1 Hz
            if (sec_pulse) begin

                // Building adaptive allocation from current measured densities
                total_cars = cars_N + cars_E + cars_S + cars_W;

                if (total_cars == 0) begin
                    alloc_N = MIN_GREEN;
                    alloc_E = MIN_GREEN;
                    alloc_S = MIN_GREEN;
                    alloc_W = MIN_GREEN;
                end else begin
                    tmp_time = (cars_N * MAX_GREEN) / total_cars;
                    if (tmp_time < MIN_GREEN) alloc_N = MIN_GREEN;
                    else if (tmp_time > MAX_GREEN) alloc_N = MAX_GREEN;
                    else alloc_N = tmp_time[7:0];

                    tmp_time = (cars_E * MAX_GREEN) / total_cars;
                    if (tmp_time < MIN_GREEN) alloc_E = MIN_GREEN;
                    else if (tmp_time > MAX_GREEN) alloc_E = MAX_GREEN;
                    else alloc_E = tmp_time[7:0];

                    tmp_time = (cars_S * MAX_GREEN) / total_cars;
                    if (tmp_time < MIN_GREEN) alloc_S = MIN_GREEN;
                    else if (tmp_time > MAX_GREEN) alloc_S = MAX_GREEN;
                    else alloc_S = tmp_time[7:0];

                    tmp_time = (cars_W * MAX_GREEN) / total_cars;
                    if (tmp_time < MIN_GREEN) alloc_W = MIN_GREEN;
                    else if (tmp_time > MAX_GREEN) alloc_W = MAX_GREEN;
                    else alloc_W = tmp_time[7:0];
                end

                // Determine next direction by weighted max score
                max_score = score_N;
                next_dir  = 2'd0;

                if (score_E > max_score) begin
                    max_score = score_E;
                    next_dir  = 2'd1;
                end
                if (score_S > max_score) begin
                    max_score = score_S;
                    next_dir  = 2'd2;
                end
                if (score_W > max_score) begin
                    max_score = score_W;
                    next_dir  = 2'd3;
                end

                // Decrement phase timer or perform transition
                if (phase_timer > 0) begin
                    phase_timer <= phase_timer - 1'b1;
                end else begin
                    // Phase transition
                    case (state)
                        N_GREEN: begin
                            state       <= N_YELLOW;
                            phase_timer <= (failsafe_mode ? FS_YELLOW : YELLOW_TIME);
                        end
                        N_YELLOW: begin
                            if (failsafe_mode) begin
                                state             <= E_GREEN;
                                phase_timer       <= FS_GREEN;
                            end else begin
                                case (next_dir)
                                    2'd0: begin state <= N_GREEN; phase_timer <= alloc_N; end
                                    2'd1: begin state <= E_GREEN; phase_timer <= alloc_E; end
                                    2'd2: begin state <= S_GREEN; phase_timer <= alloc_S; end
                                    default: begin state <= W_GREEN; phase_timer <= alloc_W; end
                                endcase
                            end
                        end
                        E_GREEN: begin
                            state       <= E_YELLOW;
                            phase_timer <= (failsafe_mode ? FS_YELLOW : YELLOW_TIME);
                        end
                        E_YELLOW: begin
                            if (failsafe_mode) begin
                                state             <= S_GREEN;
                                phase_timer       <= FS_GREEN;
                            end else begin
                                case (next_dir)
                                    2'd0: begin state <= N_GREEN; phase_timer <= alloc_N; end
                                    2'd1: begin state <= E_GREEN; phase_timer <= alloc_E; end
                                    2'd2: begin state <= S_GREEN; phase_timer <= alloc_S; end
                                    default: begin state <= W_GREEN; phase_timer <= alloc_W; end
                                endcase
                            end
                        end
                        S_GREEN: begin
                            state       <= S_YELLOW;
                            phase_timer <= (failsafe_mode ? FS_YELLOW : YELLOW_TIME);
                        end
                        S_YELLOW: begin
                            if (failsafe_mode) begin
                                state             <= W_GREEN;
                                phase_timer       <= FS_GREEN;
                            end else begin
                                case (next_dir)
                                    2'd0: begin state <= N_GREEN; phase_timer <= alloc_N; end
                                    2'd1: begin state <= E_GREEN; phase_timer <= alloc_E; end
                                    2'd2: begin state <= S_GREEN; phase_timer <= alloc_S; end
                                    default: begin state <= W_GREEN; phase_timer <= alloc_W; end
                                endcase
                            end
                        end
                        W_GREEN: begin
                            state       <= W_YELLOW;
                            phase_timer <= (failsafe_mode ? FS_YELLOW : YELLOW_TIME);
                        end
                        default: begin // W_YELLOW
                            if (failsafe_mode) begin
                                state             <= N_GREEN;
                                phase_timer       <= FS_GREEN;
                            end else begin
                                case (next_dir)
                                    2'd0: begin state <= N_GREEN; phase_timer <= alloc_N; end
                                    2'd1: begin state <= E_GREEN; phase_timer <= alloc_E; end
                                    2'd2: begin state <= S_GREEN; phase_timer <= alloc_S; end
                                    default: begin state <= W_GREEN; phase_timer <= alloc_W; end
                                endcase
                            end
                        end
                    endcase
                end

                // Fairness aging update
                if (state == N_GREEN || state == N_YELLOW) begin
                    age_N <= 5'd0;
                    if (age_E < AGE_MAX) age_E <= age_E + 1'b1;
                    if (age_S < AGE_MAX) age_S <= age_S + 1'b1;
                    if (age_W < AGE_MAX) age_W <= age_W + 1'b1;
                end else if (state == E_GREEN || state == E_YELLOW) begin
                    age_E <= 5'd0;
                    if (age_N < AGE_MAX) age_N <= age_N + 1'b1;
                    if (age_S < AGE_MAX) age_S <= age_S + 1'b1;
                    if (age_W < AGE_MAX) age_W <= age_W + 1'b1;
                end else if (state == S_GREEN || state == S_YELLOW) begin
                    age_S <= 5'd0;
                    if (age_N < AGE_MAX) age_N <= age_N + 1'b1;
                    if (age_E < AGE_MAX) age_E <= age_E + 1'b1;
                    if (age_W < AGE_MAX) age_W <= age_W + 1'b1;
                end else begin
                    age_W <= 5'd0;
                    if (age_N < AGE_MAX) age_N <= age_N + 1'b1;
                    if (age_E < AGE_MAX) age_E <= age_E + 1'b1;
                    if (age_S < AGE_MAX) age_S <= age_S + 1'b1;
                end
            end

            // Combinational-like registered outputs
            case (state)
                N_GREEN: begin
                    led_N <= 3'b100; led_E <= 3'b001; led_S <= 3'b001; led_W <= 3'b001;
                end
                N_YELLOW: begin
                    led_N <= 3'b010; led_E <= 3'b001; led_S <= 3'b001; led_W <= 3'b001;
                end
                E_GREEN: begin
                    led_N <= 3'b001; led_E <= 3'b100; led_S <= 3'b001; led_W <= 3'b001;
                end
                E_YELLOW: begin
                    led_N <= 3'b001; led_E <= 3'b010; led_S <= 3'b001; led_W <= 3'b001;
                end
                S_GREEN: begin
                    led_N <= 3'b001; led_E <= 3'b001; led_S <= 3'b100; led_W <= 3'b001;
                end
                S_YELLOW: begin
                    led_N <= 3'b001; led_E <= 3'b001; led_S <= 3'b010; led_W <= 3'b001;
                end
                W_GREEN: begin
                    led_N <= 3'b001; led_E <= 3'b001; led_S <= 3'b001; led_W <= 3'b100;
                end
                default: begin
                    led_N <= 3'b001; led_E <= 3'b001; led_S <= 3'b001; led_W <= 3'b010;
                end
            endcase

            // 2-digit countdown display for active phase timer
            tens_digit = (phase_timer / 10) % 10;
            ones_digit = phase_timer % 10;

            // ~1kHz digit multiplex from 100MHz clock
            if (seg_scan_counter == 16'd49999) begin
                seg_scan_counter <= 16'd0;
                seg_digit_sel    <= ~seg_digit_sel;
            end else begin
                seg_scan_counter <= seg_scan_counter + 1'b1;
            end

            // Basys3 is common-anode (active-low segments)
            if (seg_digit_sel) begin
                an  <= 4'b1101;     // enable digit 1 (second from right)
                seg <= seg7(tens_digit);
            end else begin
                an  <= 4'b1110;     // enable digit 0 (rightmost)
                seg <= seg7(ones_digit);
            end
            dp <= 1'b1;             // decimal point off
        end
    end

endmodule
`timescale 1ns / 1ps


module top(
    input  wire clk,
    input  wire btnC,
    input  wire btnU,
    input  wire btnD,
    input  wire [15:0] sw,
    output wire [15:0] led,
    output wire [6:0] seg,
    output wire [3:0] an,
    output wire dp
);
    // for reading no. of cars
    wire [7:0] cars_N;
    wire [7:0] cars_E;
    wire [7:0] cars_S;
    wire [7:0] cars_W;
    // health of sensors and healthiess of the communication
    wire sensor_health;
    wire comm_health;
    // 2 - green, 1 - yelow, 0 - red of each direction
    wire [2:0] led_N;
    wire [2:0] led_E;
    wire [2:0] led_S;
    wire [2:0] led_W;
    wire failsafe_mode;

    // each 4 switch in board representing the no. of cars in each direction
    assign cars_N = {2'b00,sw[3:0], 2'b00};
    assign cars_E = {2'b00, sw[7:4], 2'b00};
    assign cars_S = {2'b00, sw[11:8],2'b00};
    assign cars_W = {2'b00,sw[15:12], 2'b00};
    // health of sensors and healthiess of the communication
    assign sensor_health = ~btnU;
    assign comm_health   =~btnD;

    traffic_light_fsm dut (
        .clk(clk),
        .rst(btnC),
        .cars_N(cars_N),
        .cars_E(cars_E),
        .cars_S(cars_S),
        .cars_W(cars_W),
        .sensor_health(sensor_health),
        .comm_health(comm_health),
        .led_N(led_N),
        .led_E(led_E),
        .led_S(led_S),
        .led_W(led_W),
        .seg(seg),
        .an(an),
        .dp(dp),
        .failsafe_mode(failsafe_mode)
    );
    // LED light alignment in the board
    assign led[2:0] = led_N;
    assign led[5:3] = led_E;
    assign led[8:6] = led_S;
    assign led[11:9] = led_W;
    assign led[12] = sensor_health;
    assign led[13] = comm_health;
    assign led[14] = 1'b0;
    assign led[15] = failsafe_mode;
endmodule
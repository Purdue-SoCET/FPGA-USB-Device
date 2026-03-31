//--------------------------------------------------------------------------------------------------------
// Module  : usbfs_core_top
// Type    : synthesizable, IP's top
// Standard: Verilog 2001 (IEEE1364-2001)
// Function: A USB Full Speed (12Mbps) device controller
//--------------------------------------------------------------------------------------------------------

module usbfs_core_top #(
    parameter [ 18*8-1:0] DESCRIPTOR_DEVICE = 0,                  
    parameter [ 64*8-1:0] DESCRIPTOR_STR1   = 0,                  
    parameter [ 64*8-1:0] DESCRIPTOR_STR2   = 0,                  
    parameter [ 64*8-1:0] DESCRIPTOR_STR3   = 0,                  
    parameter [ 64*8-1:0] DESCRIPTOR_STR4   = 0,                  
    parameter [ 64*8-1:0] DESCRIPTOR_STR5   = 0,                  
    parameter [ 64*8-1:0] DESCRIPTOR_STR6   = 0,                  
    parameter [512*8-1:0] DESCRIPTOR_CONFIG = 0,                  
    parameter       [7:0] EP00_MAXPKTSIZE   = 8'h20,              
    parameter       [9:0] EP81_MAXPKTSIZE   = 10'h20,             
    parameter       [9:0] EP82_MAXPKTSIZE   = 10'h20,             
    parameter       [9:0] EP83_MAXPKTSIZE   = 10'h20,             
    parameter       [9:0] EP84_MAXPKTSIZE   = 10'h20,             
    parameter             EP81_ISOCHRONOUS  = 0,                  
    parameter             EP82_ISOCHRONOUS  = 0,                  
    parameter             EP83_ISOCHRONOUS  = 0,                  
    parameter             EP84_ISOCHRONOUS  = 0,                  
    parameter             EP01_ISOCHRONOUS  = 0,                  
    parameter             EP02_ISOCHRONOUS  = 0,                  
    parameter             EP03_ISOCHRONOUS  = 0,                  
    parameter             EP04_ISOCHRONOUS  = 0,                  
    parameter             DEBUG             = "FALSE"             
) (
    input  wire        rstn,          // active-low reset
    input  wire        clk,           // 60MHz is required
    // USB signals (MODIFIED FOR VERILATOR)
    output reg         usb_dp_pull,   // connect to USB D+ by an 1.5k resistor
    input  wire        usb_dp_i,      // USB D+ input
    input  wire        usb_dn_i,      // USB D- input
    output wire        usb_dp_o,      // USB D+ output
    output wire        usb_dn_o,      // USB D- output
    output wire        usb_oe,        // USB Output Enable
    // USB reset output
    output reg         usb_rstn,      
    // 
    output wire        sot,           
    output wire        sof,           
    // endpoint 0 (control endpoint) command response here
    output wire [63:0] ep00_setup_cmd,
    output wire [ 8:0] ep00_resp_idx,
    input  wire [ 7:0] ep00_resp,
    // endpoints
    input  wire [ 7:0] ep81_data,     
    input  wire        ep81_valid,    
    output wire        ep81_ready,    
    input  wire [ 7:0] ep82_data,     
    input  wire        ep82_valid,    
    output wire        ep82_ready,    
    input  wire [ 7:0] ep83_data,     
    input  wire        ep83_valid,    
    output wire        ep83_ready,    
    input  wire [ 7:0] ep84_data,     
    input  wire        ep84_valid,    
    output wire        ep84_ready,    
    output wire [ 7:0] ep01_data,     
    output wire        ep01_valid,    
    output wire [ 7:0] ep02_data,     
    output wire        ep02_valid,    
    output wire [ 7:0] ep03_data,     
    output wire        ep03_valid,    
    output wire [ 7:0] ep04_data,     
    output wire        ep04_valid,    
    // debug output info
    output wire        debug_en,      
    output wire [ 7:0] debug_data,    
    output wire        debug_uart_tx  
);

initial usb_dp_pull = 1'b0;
initial usb_rstn    = 1'b0;

//-------------------------------------------------------------------------------------------------------------------------------------
// USB driving signals (REMOVED TRI-STATE)
//-------------------------------------------------------------------------------------------------------------------------------------
wire        usb_dp_tx;
wire        usb_dn_tx;

//-------------------------------------------------------------------------------------------------------------------------------------
// USB bit-level RX signals
//-------------------------------------------------------------------------------------------------------------------------------------
wire        rx_sta;
wire        rx_ena;
wire        rx_bit;
wire        rx_fin;

//-------------------------------------------------------------------------------------------------------------------------------------
// USB bit-level TX signals
//-------------------------------------------------------------------------------------------------------------------------------------
wire        tx_sta;
wire        tx_req;
wire        tx_bit;
wire        tx_fin;

//-------------------------------------------------------------------------------------------------------------------------------------
// USB packet-level RX signals
//-------------------------------------------------------------------------------------------------------------------------------------
wire [ 3:0] rp_pid;
wire [10:0] rp_addr;
wire        rp_byte_en;
wire [ 7:0] rp_byte;
wire        rp_fin;
wire        rp_okay;

//-------------------------------------------------------------------------------------------------------------------------------------
// USB packet-level TX signals
//-------------------------------------------------------------------------------------------------------------------------------------
wire        tp_sta;
wire [ 3:0] tp_pid;
wire        tp_byte_req;
wire [ 7:0] tp_byte;
wire        tp_fin_n;

//-------------------------------------------------------------------------------------------------------------------------------------
// USB reset control
//-------------------------------------------------------------------------------------------------------------------------------------
localparam RESET_CYCLES = 120000000;  // 2000ms

reg  [31:0] usb_rstn_cnt = 0;

always @ (posedge clk or negedge rstn)
    if (~rstn) begin
        usb_dp_pull <= 1'b0;
        usb_rstn <= 1'b0;
        usb_rstn_cnt <= 0;
    end else begin
        if (usb_rstn_cnt < RESET_CYCLES) begin
            usb_dp_pull <= 1'b0;
            usb_rstn <= 1'b0;
            usb_rstn_cnt <= usb_rstn_cnt + 1;
        end else if (usb_dp_i != usb_dn_i) begin // UPDATED TO USE SPLIT PINS
            usb_dp_pull <= 1'b1;
            usb_rstn <= 1'b1;
            usb_rstn_cnt <= RESET_CYCLES + 300;
        end else if (usb_rstn_cnt > RESET_CYCLES) begin
            usb_dp_pull <= 1'b1;
            usb_rstn <= 1'b1;
            usb_rstn_cnt <= usb_rstn_cnt - 1;
        end else begin
            usb_dp_pull <= 1'b1;
            usb_rstn <= 1'b0;
        end
    end

//-------------------------------------------------------------------------------------------------------------------------------------
// USB D+ and D- direct driver assignments
//-------------------------------------------------------------------------------------------------------------------------------------
assign usb_dp_o = usb_dp_tx;
assign usb_dn_o = usb_dn_tx;

//-------------------------------------------------------------------------------------------------------------------------------------
// USB bit-level
//-------------------------------------------------------------------------------------------------------------------------------------
usbfs_bitlevel u_usbfs_bitlevel (
    .rstn               ( usb_rstn           ),
    .clk                ( clk                ),
    .usb_oe             ( usb_oe             ),
    .usb_dp_tx          ( usb_dp_tx          ),
    .usb_dn_tx          ( usb_dn_tx          ),
    .usb_dp_rx          ( usb_dp_i           ), // UPDATED TO USE SPLIT PINS
    .usb_dn_rx          ( usb_dn_i           ), // UPDATED TO USE SPLIT PINS
    .rx_sta             ( rx_sta             ),
    .rx_ena             ( rx_ena             ),
    .rx_bit             ( rx_bit             ),
    .rx_fin             ( rx_fin             ),
    .tx_sta             ( tx_sta             ),
    .tx_req             ( tx_req             ),
    .tx_bit             ( tx_bit             ),
    .tx_fin             ( tx_fin             )
);

//-------------------------------------------------------------------------------------------------------------------------------------
// USB packet-level RX to bit-level RX
//-------------------------------------------------------------------------------------------------------------------------------------
usbfs_packet_rx u_usbfs_packet_rx (
    .rstn               ( usb_rstn           ),
    .clk                ( clk                ),
    .rx_sta             ( rx_sta             ),
    .rx_ena             ( rx_ena             ),
    .rx_bit             ( rx_bit             ),
    .rx_fin             ( rx_fin             ),
    .rp_pid             ( rp_pid             ),
    .rp_addr            ( rp_addr            ),
    .rp_byte_en         ( rp_byte_en         ),
    .rp_byte            ( rp_byte            ),
    .rp_fin             ( rp_fin             ),
    .rp_okay            ( rp_okay            )
);

//-------------------------------------------------------------------------------------------------------------------------------------
// USB packet-level TX to bit-level TX
//-------------------------------------------------------------------------------------------------------------------------------------
usbfs_packet_tx u_usbfs_packet_tx (
    .rstn               ( usb_rstn           ),
    .clk                ( clk                ),
    .tp_sta             ( tp_sta             ),
    .tp_pid             ( tp_pid             ),
    .tp_byte_req        ( tp_byte_req        ),
    .tp_byte            ( tp_byte            ),
    .tp_fin_n           ( tp_fin_n           ),
    .tx_sta             ( tx_sta             ),
    .tx_req             ( tx_req             ),
    .tx_bit             ( tx_bit             ),
    .tx_fin             ( tx_fin             )
);

//-------------------------------------------------------------------------------------------------------------------------------------
// USB transaction-level
//-------------------------------------------------------------------------------------------------------------------------------------
usbfs_transaction #(
    .DESCRIPTOR_DEVICE  ( DESCRIPTOR_DEVICE  ),
    .DESCRIPTOR_STR1    ( DESCRIPTOR_STR1    ),
    .DESCRIPTOR_STR2    ( DESCRIPTOR_STR2    ),
    .DESCRIPTOR_STR3    ( DESCRIPTOR_STR3    ),
    .DESCRIPTOR_STR4    ( DESCRIPTOR_STR4    ),
    .DESCRIPTOR_STR5    ( DESCRIPTOR_STR5    ),
    .DESCRIPTOR_STR6    ( DESCRIPTOR_STR6    ),
    .DESCRIPTOR_CONFIG  ( DESCRIPTOR_CONFIG  ),
    .EP00_MAXPKTSIZE    ( EP00_MAXPKTSIZE    ),
    .EP81_MAXPKTSIZE    ( EP81_MAXPKTSIZE    ),
    .EP82_MAXPKTSIZE    ( EP82_MAXPKTSIZE    ),
    .EP83_MAXPKTSIZE    ( EP83_MAXPKTSIZE    ),
    .EP84_MAXPKTSIZE    ( EP84_MAXPKTSIZE    ),
    .EP81_ISOCHRONOUS   ( EP81_ISOCHRONOUS   ),
    .EP82_ISOCHRONOUS   ( EP82_ISOCHRONOUS   ),
    .EP83_ISOCHRONOUS   ( EP83_ISOCHRONOUS   ),
    .EP84_ISOCHRONOUS   ( EP84_ISOCHRONOUS   ),
    .EP01_ISOCHRONOUS   ( EP01_ISOCHRONOUS   ),
    .EP02_ISOCHRONOUS   ( EP02_ISOCHRONOUS   ),
    .EP03_ISOCHRONOUS   ( EP03_ISOCHRONOUS   ),
    .EP04_ISOCHRONOUS   ( EP04_ISOCHRONOUS   )
) u_usbfs_transaction (
    .rstn               ( usb_rstn           ),
    .clk                ( clk                ),
    .rp_pid             ( rp_pid             ),
    .rp_endp            ( rp_addr[10:7]      ),
    .rp_byte_en         ( rp_byte_en         ),
    .rp_byte            ( rp_byte            ),
    .rp_fin             ( rp_fin             ),
    .rp_okay            ( rp_okay            ),
    .tp_sta             ( tp_sta             ),
    .tp_pid             ( tp_pid             ),
    .tp_byte_req        ( tp_byte_req        ),
    .tp_byte            ( tp_byte            ),
    .tp_fin_n           ( tp_fin_n           ),
    .sot                ( sot                ),
    .sof                ( sof                ),
    .ep00_setup_cmd     ( ep00_setup_cmd     ),
    .ep00_resp_idx      ( ep00_resp_idx      ),
    .ep00_resp          ( ep00_resp          ),
    .ep81_data          ( ep81_data          ),
    .ep81_valid         ( ep81_valid         ),
    .ep81_ready         ( ep81_ready         ),
    .ep82_data          ( ep82_data          ),
    .ep82_valid         ( ep82_valid         ),
    .ep82_ready         ( ep82_ready         ),
    .ep83_data          ( ep83_data          ),
    .ep83_valid         ( ep83_valid         ),
    .ep83_ready         ( ep83_ready         ),
    .ep84_data          ( ep84_data          ),
    .ep84_valid         ( ep84_valid         ),
    .ep84_ready         ( ep84_ready         ),
    .ep01_data          ( ep01_data          ),
    .ep01_valid         ( ep01_valid         ),
    .ep02_data          ( ep02_data          ),
    .ep02_valid         ( ep02_valid         ),
    .ep03_data          ( ep03_data          ),
    .ep03_valid         ( ep03_valid         ),
    .ep04_data          ( ep04_data          ),
    .ep04_valid         ( ep04_valid         )
);

generate
if (DEBUG == "TRUE") begin
    assign debug_en = 1'b0;
    assign debug_data = 8'h0;
    assign debug_uart_tx = 1'b1;
end else begin
    assign debug_en = 1'b0;
    assign debug_data = 8'h0;
    assign debug_uart_tx = 1'b1;
end
endgenerate

endmodule
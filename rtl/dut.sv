module dut #(
  parameter int DRAM_ADDRESS_WIDTH = 32,
  parameter int DRAM_DQ_WIDTH = 8
)(
  // Clock and reset
  input  wire clk,
  input  wire reset_n,
  // Handshake
  input  wire start,
  output logic ready,
  // Unified DRAM
  output logic [1:0] CMD,
  output logic [DRAM_ADDRESS_WIDTH-1:0] addr,
  input  wire [DRAM_DQ_WIDTH-1:0] dout,
  output logic [DRAM_DQ_WIDTH-1:0] din,
  output logic oe
);


  // controller signals
  logic        go, done;
  logic        rd_more, wr_more, load_rd, load_wr;
  logic        wr_launch, beat_valid, out_en, wbuf_valid, load_wbuf;
  logic        last_beat, load_k, load_i;
  logic        stall, last_col, y_valid;
  logic [2:0]  beat;
  logic [6:0]  slot;
  assign go = start & ready;
  assign oe = out_en;


  // main FSM
  // for FSM, IDLE 000, READ_KERNELS 001, READ_IMAGE 010, PROCESS 011, DRAIN 100
  typedef enum logic [2:0] {IDLE = 3'b000, READ_KERNELS = 3'b001, READ_IMAGE = 3'b010, PROCESS = 3'b011, DRAIN = 3'b100} state_t;

  state_t state, next_state;

  always_comb begin
    next_state = state;
    case(state)
      IDLE:         if (go)                         next_state = READ_KERNELS;
      READ_KERNELS: if (load_k && (slot == 7'd15))  next_state = READ_IMAGE;
      READ_IMAGE:   if (load_i && (slot == 7'd127)) next_state = PROCESS;
      PROCESS:      if (!wr_more)                   next_state = DRAIN;
      DRAIN:        if (done)                       next_state = IDLE;
      default:                                      next_state = IDLE;
    endcase
  end

  always_ff @(posedge clk)
    if (!reset_n) state <= IDLE;
    else          state <= next_state;

  // datapath signals
  logic [63:0]            word_full, wbuf;
  logic [15:0][7:0]       kernel;
  logic [4:0][4:0][7:0]   patch;
  logic [2:0]             kernel_sel;
  logic [3:0]             i, j;
  logic                   in_process, en;
  logic [3:0]             i1, j1, i2, j2;
  logic signed [19:0]     unit0, unit1, unit2, unit3;
  logic signed [19:0]     A0, A1, A2, A3, P;
  logic [7:0]             Y;
  logic signed [19:0]     P_q;

  always_ff @(posedge clk)
    if (en) P_q <= P;

  assign in_process = (state == PROCESS);   // after the state register

  bus_controller_cmd bcc(clk, reset_n, go, wbuf_valid, 
                          rd_more, wr_more, load_rd, load_wr, addr, CMD);
  bus_controller_data bcd(clk, reset_n, start, CMD, beat, wr_more, load_wbuf, wbuf, 
                          wr_launch, beat_valid, out_en, wbuf_valid, ready, done, din);
  byte_capture bc(clk, reset_n, dout, beat_valid, word_full);
  load_strobes ls(clk, reset_n, beat_valid, out_en, state, 
                          last_beat, load_k, load_i, beat);
  storage s(clk, reset_n, go, last_beat, load_k, load_i, kernel_sel, i, j, word_full,
                          kernel, patch, slot);
  operand_feed of(clk, en, kernel, patch, i2, j2,
                          unit0, unit1, unit2, unit3);
  LeakyReLU l0(unit0, A0);
  LeakyReLU l1(unit1, A1);
  LeakyReLU l2(unit2, A2);
  LeakyReLU l3(unit3, A3);
  average_pooling ap(A0, A1, A2, A3, P);
  clip_and_bias cab(P_q, Y);
  write_packer wp(clk, reset_n, go, Y, y_valid, wr_launch, wbuf_valid,
                          load_wbuf, stall, last_col, wbuf);
  sequencer sq(clk, reset_n, go, in_process, stall,
                          kernel_sel, i, j, i1, j1, i2, j2, en, y_valid);

endmodule

module sequencer (
  input  logic       clk, reset_n, go,
  input  logic       in_process,      // state == PROCESS
  input  logic       stall,
  output logic [2:0] k,
  output logic [3:0] i, j,            // position being fed to storage now
  output logic [3:0] i1, j1, i2, j2,         
  output logic       en,              // = ~stall: clock enable for C and stage 1
  output logic       y_valid          // Y is a real byte the packer may take
);
  logic finished, run, v1, v2, v3, last_pos;

  assign en       = ~stall;
  assign run      = in_process & ~finished;
  assign last_pos = (k == 3'd7) && (i == 4'd14) && (j == 4'd14);

  // k, i, j: one pooled output per cycle, kernel-major (matches the DRAM order)
  always_ff @(posedge clk)
    if (!reset_n || go) begin
      k <= '0; i <= '0; j <= '0; finished <= 1'b0;
    end else if (run && en) begin
      if (last_pos)      finished <= 1'b1;
      if (j == 4'd14) begin
        j <= '0;
        if (i == 4'd14) begin i <= '0; k <= k + 3'd1; end
        else            i <= i + 4'd1;
      end else          j <= j + 4'd1;
    end

  // stage 1 travels with the C registers
  always_ff @(posedge clk)
    if (!reset_n || go) begin
      v1 <= 1'b0;
      v2 <= 1'b0;
      v3 <= 1'b0;
    end
    else if (en) begin
      v1 <= run;
      i1 <= i;
      j1 <= j;
      v2 <= v1;
      i2 <= i1;
      j2 <= j1;
      v3 <= v2;
    end

  assign y_valid = v3 & en;
endmodule

module bus_controller_cmd (
  input  logic        clk,
  input  logic        reset_n,
  input  logic        go, // start & ready
  input  logic        wbuf_valid,
  output logic        rd_more,
  output logic        wr_more,
  output logic        load_rd,
  output logic        load_wr,
  output logic [31:0] addr,
  output logic [1:0]  CMD
);

  // phase counting
  logic [2:0] phase_count;
  logic phase0, phase1;

  always_ff @(posedge clk) 
    if (!reset_n || go) phase_count <= '0;
    else                phase_count <= phase_count + 1'b1; 

  assign phase0 = phase_count == 3'b000;
  assign phase1 = phase_count == 3'b001;

  // read and write counting
  logic [7:0] rd_count;
  logic [7:0] wr_count;

  always_ff @(posedge clk) 
    if (!reset_n)       rd_count <= 8'd144;
    else if (go)        rd_count <= '0;
    else if (load_rd)   rd_count <= rd_count + 8'd1;
    else                rd_count <= rd_count;

  always_ff @(posedge clk) 
    if (!reset_n)       wr_count <= 8'd240;
    else if (go)        wr_count <= '0;
    else if (load_wr)   wr_count <= wr_count + 8'd1;
    else                wr_count <= wr_count;

  assign rd_more = rd_count < 8'd144;
  assign wr_more = wr_count < 8'd240;

  // write enable logic
  logic wr_enable;
  
  always_ff @(posedge clk) begin
    if (!reset_n || go) wr_enable <= 1'b0;
    else                wr_enable <= (~rd_more & phase0) | wr_enable;

  end

  assign load_rd = rd_more & phase0;
  assign load_wr = wr_enable & wr_more & wbuf_valid & phase1;

  
  // address calculation

  always_ff @(posedge clk) begin
    if (!reset_n)       addr <= '0;
    else case({load_wr, load_rd})
        2'b01:   addr <= {rd_count, 3'b000} + ((rd_count >= 8'd16) ? 8'h80 : 8'h00);
        2'b10:   addr <= {wr_count, 3'b000} + 12'h600;
        default: addr <= addr;
      endcase
  end

  // CMD: IDLE 00, READ 01, WRITE 10
  always_ff @(posedge clk) begin
    if (!reset_n) CMD <= 2'b00;
    else          CMD <= {load_wr, load_rd};
  end
endmodule

module bus_controller_data (
  input  logic        clk,
  input  logic        reset_n,
  input  logic        start,
  input  logic [1:0]  CMD,
  input  logic [2:0]  beat,
  input  logic        wr_more,
  input  logic        load_wbuf,
  input  logic [63:0] wbuf,
  output logic        wr_launch,
  output logic        beat_valid,
  output logic        out_en,
  output logic        wbuf_valid,
  output logic        ready,
  output logic        done,
  output logic [7:0]  din
);

  logic [1:0] d1, d2, d3, d4, d5;
  logic rd_launch;
  // command ff chain
  always_ff @(posedge clk) begin
    if (!reset_n) {d1, d2, d3, d4, d5} <= '0;
    else          {d1, d2, d3, d4, d5} <= {CMD, d1, d2, d3, d4};
  end

  assign wr_launch = (d4 == 2'b10);
  assign rd_launch = (d5 == 2'b01);

  logic last;
  assign last = (beat == 3'd7);

  always_ff @(posedge clk) 
    if (!reset_n)     beat_valid <= 1'b0;
    else              beat_valid <= (~last & beat_valid) | rd_launch;

  always_ff @(posedge clk) 
    if (!reset_n)     out_en <= 1'b0;
    else              out_en <= (~last & out_en) | wr_launch;

  always_ff @(posedge clk) 
    if (!reset_n)     wbuf_valid <= 1'b0;
    else              wbuf_valid <= (~wr_launch & wbuf_valid) | load_wbuf;

  assign done = out_en & last & ~wr_launch & ~wr_more;

  always_ff @(posedge clk)
    if (!reset_n)     ready <= 1'b1;
    else              ready <= (ready & ~start) | done;

  logic [63:0] wshift;

  always_ff @(posedge clk)
    if (wr_launch)    wshift <= wbuf;
    else if (out_en)  wshift <= {wshift[55:0], 8'h00};
    else              wshift <= wshift;

  assign din = wshift[63:56];
endmodule

module byte_capture (
  input  logic        clk,
  input  logic        reset_n,
  input  logic [7:0]  dout,
  input  logic        beat_valid,
  output logic [63:0] word_full
);
  logic [63:0] word;

  assign word_full = {word[55:0], dout[7:0]};

  always_ff @(posedge clk) begin
    if (!reset_n) begin
      word <= '0;
    end
    else begin
      if (beat_valid) begin
        word <= word_full;
      end
      else begin
        word <= word;
      end
    end
  end
endmodule

module load_strobes (
  input  logic clk,
  input  logic reset_n,
  input  logic beat_valid,
  input  logic out_en,
  input  logic [2:0] state,
  output logic last_beat,
  output logic load_k,
  output logic load_i,
  output logic [2:0] beat
);

  always_ff @(posedge clk)
    if (!reset_n)   beat <= '0;
    else            beat <= (beat_valid | out_en) ? (beat + 1'b1) : beat;

  assign last_beat = (beat == 3'd7) & beat_valid;
  assign load_k = (state == 3'b001) & last_beat;
  assign load_i = (state == 3'b010) & last_beat;
endmodule


module storage (
  input  logic        clk,
  input  logic        reset_n,
  input  logic        go,
  input  logic        last_beat,
  input  logic        load_k,
  input  logic        load_i,
  input  logic [2:0]  kernel_sel,
  input  logic [3:0]  i,
  input  logic [3:0]  j,
  input  logic [63:0] word_full,
  output logic [15:0][7:0]      kernel,
  output logic [4:0][4:0][7:0]  patch,
  output logic [6:0]            slot
);

  always_ff @(posedge clk)
    if (!reset_n || go)               slot <= '0;
    else if (load_k && slot == 7'd15) slot <= '0;
    else if (last_beat)               slot <= slot + 7'd1;
    else                              slot <= slot;

  // flat bit vectors: byte b sits in bits [8b+7:8b] (Icarus cannot part-select 2-D packed arrays)
  logic [1023:0] kb;   // 128 kernel bytes
  logic [8191:0] ib;   // 1,024 image bytes

  always_ff @(posedge clk)
    if (load_k) kb[64*slot[3:0] +: 64] <= word_full;

  always_ff @(posedge clk)
    if (load_i) ib[64*slot +: 64] <= word_full;

  assign kernel = kb[128*kernel_sel +: 128];

  for (genvar r = 0; r < 5; r++) begin : g_row
    for (genvar c = 0; c < 5; c++) begin : g_col
      assign patch[r][c] = (((2*i + r) < 32) && ((2*j + c) < 32))
                           ? ib[8*(32*(2*i + r) + (2*j + c)) +: 8] : 8'h00;
    end
  end

endmodule

module convolution(
  input  logic clk,
  input  logic en,
  input  logic [15:0][7:0] x,
  input  logic [15:0][7:0] k,
  output logic signed [19:0] c
);
  logic signed [15:0] products [16];
  logic signed [16:0] sum0 [8];
  logic signed [17:0] sum1 [4];
  logic signed [18:0] sum2 [2];

  for (genvar b = 0; b < 16; b++) begin : g_prod
    assign products[b] = $signed(x[b]) * $signed(k[b]);
  end
  for (genvar a = 0; a < 8; a++) begin : g_sum0
    assign sum0[a] = products[2*a] + products[2*a + 1];
  end
  for (genvar a = 0; a < 4; a++) begin : g_sum1
    assign sum1[a] = sum0[2*a] + sum0[2*a + 1];
  end
  for (genvar a = 0; a < 2; a++) begin : g_sum2
    assign sum2[a] = sum1[2*a] + sum1[2*a + 1];
  end

  always_ff @(posedge clk)
    if (en) c <= sum2[0] + sum2[1];
endmodule

module operand_feed(
  input  logic        clk,
  input  logic        en,
  input  logic [15:0][7:0] kernel,
  input  logic [4:0][4:0][7:0] patch,
  input  logic [3:0]  i,
  input  logic [3:0]  j,
  output logic [19:0] unit0,
  output logic [19:0] unit1,
  output logic [19:0] unit2,
  output logic [19:0] unit3
);
  // 0 for (0,0), 1 for (0,1), 2 for (1,0), 3 for (1,1)
  // x for getting the 4x4, conv for outputs
  logic [15:0][7:0] x0;
  logic [15:0][7:0] x1;
  logic [15:0][7:0] x2;
  logic [15:0][7:0] x3;

  logic signed [19:0] conv0;
  logic signed [19:0] conv1;
  logic signed [19:0] conv2;
  logic signed [19:0] conv3;

  logic [4:0][4:0][7:0] patch_q;
  logic [15:0][7:0]     kernel_q;

  for (genvar m = 0; m < 4; m++) begin : g_m
    for (genvar n = 0; n < 4; n++) begin : g_n
      assign x0[4*m + n] = patch_q[m][n];
      assign x1[4*m + n] = patch_q[m][n + 1];
      assign x2[4*m + n] = patch_q[m + 1][n];
      assign x3[4*m + n] = patch_q[m + 1][n + 1];
    end
  end
  
  always_ff @(posedge clk) 
    if (en) begin
      patch_q <= patch;
      kernel_q <= kernel;
    end

  convolution c0(clk, en, x0, kernel_q, conv0);
  convolution c1(clk, en, x1, kernel_q, conv1);
  convolution c2(clk, en, x2, kernel_q, conv2);
  convolution c3(clk, en, x3, kernel_q, conv3);

  assign unit0 = conv0;
  assign unit1 = (j == 4'd14)                 ? '0 : conv1;
  assign unit2 = (i == 4'd14)                 ? '0 : conv2;
  assign unit3 = (i == 4'd14 || j == 4'd14)   ? '0 : conv3;
endmodule

module LeakyReLU(
  input  logic signed [19:0] C,
  output logic signed [19:0] A
);

  always_comb begin
    if (C[19]) A = (C + 3) >>> 2;
    else       A = C; 
  end
endmodule

module average_pooling(
  input  logic signed [19:0] A0,
  input  logic signed [19:0] A1,
  input  logic signed [19:0] A2,
  input  logic signed [19:0] A3,
  output logic signed [19:0] P
);
  logic signed [21:0] sum;
  logic signed [21:0] adj;
  assign sum = (A0 + A1 + A2 + A3);
  assign adj = sum + (sum[21] ? 22'sd3 : 22'sd0);
  assign P = adj[21:2];
endmodule

module clip_and_bias(
  input  logic [19:0] P,
  output logic [7:0]  Y
);
  logic pos_overflow;
  logic neg_overflow;

  assign pos_overflow = (|P[18:7] & ~P[19]);
  assign neg_overflow = (~(&P[18:7]) & P[19]);

  assign Y = neg_overflow ? 8'd0 : (pos_overflow ? 8'hFF : ({~P[7], P[6:0]}));
endmodule

module write_packer(
  input  logic       clk,
  input  logic       reset_n,
  input  logic       go,
  input  logic [7:0] Y,
  input  logic       y_valid,
  input  logic       wr_launch,
  input  logic       wbuf_valid,
  output logic       load_wbuf,
  output logic       stall,
  output logic       last_col,
  output logic [63:0] wbuf
);

  logic [63:0] word;
  logic        word_done, word_ready, wbuf_free;

  

  always_ff @(posedge clk) begin
    case ({last_col, y_valid})
      2'b01: word <= {Y, word[63:8]};
      2'b11: word <= {8'b0, Y, word[63:16]};
      default: word <= word;
    endcase
  end

  logic [3:0] byte_counter;

  always_ff @(posedge clk) begin
    if (!reset_n || go) byte_counter <= '0;
    else begin
      case ({last_col, y_valid})
        2'b01: byte_counter <= byte_counter + 1;
        2'b11: byte_counter <= '0;
        default: byte_counter <= byte_counter;
      endcase
    end
  end

  assign last_col = byte_counter == 4'd14;
  assign word_done = (last_col | (byte_counter == 4'd7)) & y_valid;

  assign wbuf_free = ~wbuf_valid | wr_launch;
  assign load_wbuf = word_ready & wbuf_free;
  assign stall     = word_ready & ~wbuf_free;

  always_ff @(posedge clk)
    if (!reset_n || go) word_ready <= 1'b0;
    else if (word_done) word_ready <= 1'b1;
    else if (load_wbuf) word_ready <= 1'b0;

  always_ff @(posedge clk)
    if (load_wbuf) wbuf <= word;
    else           wbuf <= wbuf;
endmodule

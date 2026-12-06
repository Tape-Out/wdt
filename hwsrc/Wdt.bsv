package Wdt;

import RegIf::*;
import WdtRegs::*;

function Reg#(t) roReg(t init) = interface Reg;
  method t _read = init;
  method Action _write(t _) = noAction;
endinterface;

// 本包不认识任何总线：对外只给中立的 RegIf，接哪种总线由 wrap 或装配决定。
typedef struct {
  Bool window;
  Bool lock;
} WdtCfg;

// 喂狗口令。写别的值一律无效——跑飞的程序随手写一个字过来的概率因此很低。
Bit#(32) feedKey = 32'hA5A5_5A5A;

interface WdtPins;
  (* always_ready, result = "rst_out" *) method Bit#(1) rst_out;
endinterface

interface WdtIfc#(numeric type aw, numeric type dw, numeric type width);
  interface RegIf#(aw, dw) regs;
  interface WdtPins        pins;
  (* always_ready *) method Bool irq;
endinterface

module mkWdt#(WdtCfg cfg)(WdtIfc#(aw, dw, width))
    provisos (Mul#(TDiv#(dw, 8), 8, dw), Add#(_a, 8, aw), Add#(_b, width, dw),
              Add#(_c, 32, dw), Add#(_d, 1, dw), Add#(_e, 2, dw));

  WdtRegsIfc#(aw, dw, width) r <- mkWdtRegs(
      WdtRegsCfg { window: cfg.window, lock: cfg.lock });

  Reg#(Bool) locked     = roReg(False);
  Reg#(Bool) permLocked = roReg(False);
  if (cfg.lock) begin
    locked     <- mkReg(False);
    permLocked <- mkReg(False);
    rule drive_lock_sts;
      r.lock_sts_locked_in(pack(locked));
      r.lock_sts_perm_in(pack(permLocked));
    endrule
  end

  Reg#(Bool)  swIrq   <- mkReg(False);
  Wire#(Bool) irqSetW <- mkDWire(False);
  Wire#(Bool) irqClrW <- mkDWire(False);

  rule track_sw_irq;
    if (irqClrW) swIrq <= False;
    else if (irqSetW) swIrq <= True;
  endrule

  Bit#(8) w8 = fromInteger(valueOf(width));
  rule drive_id;
    r.arch_id_in(32'h0600_0009);
    r.cap_in({ w8, 22'h0, pack(cfg.lock), pack(cfg.window) });
    r.version_in(32'h0001_0000);
  endrule

  Reg#(Bit#(width)) cnt   <- mkReg(0);
  Reg#(Bool)        fired <- mkReg(False);
  Reg#(Bool)        fedPend <- mkReg(False);
  // 使能的上升沿要装载计数器。不装的话，使能那一拍计数器还是 0，
  // 当场就判过期——跟 timer 的比较值复位为 0 是同一类毛病。
  Reg#(Bit#(1))     enPrev  <- mkReg(0);

  // swmod 的脉冲与寄存器的新值差一拍：脉冲在写的当拍发出，寄存器下一拍才有新值。
  // 所以先记下脉冲，下一拍再读口令。
  rule mark;
    fedPend <= r.feed_key_wr;
  endrule

  rule tick;
    r.cnt_in(cnt);
    enPrev <= r.ctrl_en;
    Bool armed = r.ctrl_en == 1 && enPrev == 0;
    Bool fed   = armed || (fedPend && r.feed_key == feedKey);
    // 开了窗口就不许喂早：喂早跟喂晚一样算故障，这正是窗口看门狗的用处
    // 刚使能的那一次装载不算「喂早」
    Bool early = cfg.window && fed && !armed && cnt > r.win;
    if (fed && !early) begin
      cnt   <= r.load;
      fired <= False;
    end else if (r.ctrl_en == 1) begin
      if (cnt == 0) begin
        fired <= True;
        // 周期模式：到期即自动重装，不必等软件来喂。不这么做，中断周期里
        // 就掺进了中断服务的时间——手册 14.9 造 wdogzerocmp 正是为了这个。
        if (r.ctrl_periodic == 1) cnt <= r.load;
      end else
        cnt <= cnt - 1;
    end
    if (early) fired <= True;
  endrule

  Bit#(32) keyLock   = 32'h5744_544C; // "WDTL"
  Bit#(32) keyUnlock = 32'h5744_5455; // "WDTU"
  Bit#(32) keyPerm   = 32'h5744_5450; // "WDTP"

  interface RegIf regs;
    method ActionValue#(RegRsp#(dw)) access(RegReq#(aw, dw) req);
      Bit#(8) a = truncate(req.addr);
      if (cfg.lock && req.write && a == 8'h14) begin
        Bit#(32) kd = truncate(req.wdata);
        if (kd == keyLock) begin
          locked <= True;
          return RegRsp { rdata: 0, err: False };
        end else if (kd == keyPerm) begin
          locked <= True;
          permLocked <= True;
          return RegRsp { rdata: 0, err: False };
        end else if (kd == keyUnlock) begin
          if (permLocked) return RegRsp { rdata: 0, err: True };
          else begin
            locked <= False;
            return RegRsp { rdata: 0, err: False };
          end
        end else begin
          return RegRsp { rdata: 0, err: True };
        end
      end else if (cfg.lock && req.write && locked && a < 8'h10) begin
        return RegRsp { rdata: 0, err: True };
      end else if (cfg.lock && !req.write && a == 8'h18) begin
        Bit#(2) st2 = { pack(permLocked), pack(locked) };
        return RegRsp { rdata: zeroExtend(st2), err: False };
      end else begin
        if (req.write && req.wstrb[0] == 1) begin
          if (a == 8'h1C && req.wdata[0] == 1) irqSetW <= True;
          if (a == 8'h20 && req.wdata[0] == 1) irqClrW <= True;
        end
        let rsp <- r.regs.access(req);
        return rsp;
      end
    endmethod
  endinterface
  interface WdtPins pins;
    method Bit#(1) rst_out = (fired && r.ctrl_rstmode == 1) ? 1 : 0;
  endinterface
  method Bool irq = (fired && r.ctrl_rstmode == 0) || swIrq;
endmodule

endpackage

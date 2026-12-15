"use strict";

const robot = (() => {
  const bridge = window.RobotBluetooth;
  let buffer = new Uint8Array(), logTail = "", boundary = 0, stopVersion = 0;
  let deviceAddress = "", origin = null, goal = {col: 5, row: 1};
  let nav = {}, navFrames = 0, frames = 0, dataFrames = 0, errors = 0;
  let scan = Array(360).fill(0), pose = {x: 0, y: 0, h: 90, imu: 0, speed: 0};
  let lastRx = -Infinity, lastNav = -Infinity, session = 0;
  let bench = false, busy = false, cruise = null, started = null, elapsed = 0;
  let lines = [], trail = [], plan = [], message = null, record = 0;
  let grid = new Int8Array(10000), mapDirty = false, mapUrl = "", known = 0, occupied = 0;
  const mapCanvas = document.createElement("canvas");
  mapCanvas.width = mapCanvas.height = 100;
  const mapCtx = mapCanvas.getContext("2d");
  const decoder = new TextDecoder();

  function resetMap() {
    grid.fill(0);
    trail = [];
    plan = [];
    scan.fill(0);
    mapDirty = true;
  }

  function integrate() {
    if (!origin) return;
    const [dx, dy] = [[pose.x,pose.y],[pose.y,-pose.x],[-pose.x,-pose.y],[-pose.y,pose.x]][origin.heading];
    const x = dx + (origin.col-1)*700, y = dy + (5-origin.row)*700;
    if (trail.length === 0 || Math.hypot(pose.x-trail.at(-1)[0],pose.y-trail.at(-1)[1]) >= 20) {
      trail.push([pose.x, pose.y]);
      if (trail.length > 600) trail.shift();
    }
    const ox = Math.floor((x+1000)/50), oy = Math.floor((y+1000)/50);
    for (let bin=0; bin<360; bin+=2) {
      const distance = scan[bin];
      if (distance < 150 || distance >= 4000) continue;
      const angle = (pose.h - origin.heading*90 - bin)*Math.PI/180;
      let col=ox, row=oy;
      const tx=Math.floor((x+distance*Math.cos(angle)+1000)/50);
      const ty=Math.floor((y+distance*Math.sin(angle)+1000)/50);
      const width=Math.abs(tx-col), height=-Math.abs(ty-row);
      const sx=col<tx?1:-1, sy=row<ty?1:-1;
      let err=width+height;
      while (col>=0 && row>=0 && col<100 && row<100) {
        const index=row*100+col, hit=col===tx && row===ty;
        grid[index]=Math.max(-80, Math.min(80, grid[index]+(hit?17:-8)));
        if (hit) break;
        const next=2*err;
        if (next>=height) {err+=height; col+=sx;}
        if (next<=width) {err+=width; row+=sy;}
      }
    }
    mapDirty = true;
  }

  function renderMap() {
    if (!mapDirty) return;
    mapDirty=false;
    let count=0, walls=0;
    const image=mapCtx.createImageData(100,100);
    for (let i=0;i<10000;i++) {
      const offset=((99-Math.floor(i/100))*100+i%100)*4;
      const hit=grid[i]>=13, free=grid[i]<=-13;
      if (hit || free) count++;
      if (hit) walls++;
      image.data.set(hit?[30,41,59,255]:free?[219,234,254,255]:[251,252,255,255],offset);
    }
    mapCtx.putImageData(image,0,0);
    mapUrl=mapCanvas.toDataURL();
    known=count;
    occupied=walls;
  }

  function log(line) {
    if (originReply) originReply(line);
    if (line.startsWith("[guard]")) return;
    lines.push(line);
    if (lines.length>80) lines.shift();
    const match=line.match(/^\[1s\] PLAN: n\d+ (.+)$/);
    if (match) plan=match[1].split(/\s+/).map(v=>v.split(",").map(Number))
      .filter(p=>p.length===2 && p.every(Number.isFinite));
    if (line === "[1s] PLAN: --") plan=[];
    const speed=line.match(/^\[speed\] cruise (?:\d+ -> )?(\d+)/);
    if (speed) cruise=Number(speed[1]);
    if (line.startsWith("[reset]")) {
      boundary++;
      stopVersion++;
      origin=null;
      resetMap();
    }
  }

  function decode(type, payload) {
    const d=new DataView(payload.buffer,payload.byteOffset,payload.length);
    const i=(p)=>d.getInt16(p,true), u=(p)=>d.getUint16(p,true);
    if (type===1 && payload.length>=730 && u(8)===360) {
      pose.imu=i(0)/100;
      scan=Array.from({length:360},(_,n)=>u(10+2*n));
      if (payload.length>=734 && !navFrames) {
        pose.x=i(730); pose.y=i(732); pose.h=pose.imu+90;
      }
      dataFrames++;
      if (nav.run && dataFrames%3===0) integrate();
    }
    if (type!==3 || payload.length<47 || 47+payload[46]>payload.length) return;
    const flags=payload[30], end=47+payload[46], tick=d.getUint32(0,true);
    if (nav.t_ms !== undefined && tick<nav.t_ms && nav.t_ms-tick<0x80000000) {
      boundary++; stopVersion++; origin=null; resetMap(); started=null; elapsed=0;
    }
    const running=!!(flags&16);
    if (!nav.run && running) started=performance.now();
    if (nav.run && !running && started!==null) elapsed=performance.now()-started;
    nav={t_ms:tick,state:String.fromCharCode(payload[28]),planner:String.fromCharCode(payload[29]),
         flags, run:running, gyro_clip:!!(flags&2),heading_wheels:!!(flags&4),
         gz:i(10)/10,v:i(12),w:i(14)/10,tgt_l:i(16),tgt_r:i(18),fb_l:i(20),fb_r:i(22),
         pwm_l:i(24),pwm_r:i(26),plan_us:u(32),plan_us_max:u(34),gyro_sat:u(36),
         windup:u(38),pivot_holds:u(40),q_path:payload[42],scale_pct:payload[45]};
    if (payload[43] && payload[44]) goal={col:payload[43],row:payload[44]};
    if (payload.length>=end+16 && payload[end]>=1) {
      Object.assign(nav,{wall_l:u(end+1),wall_r:u(end+3),wall_f:u(end+5),ogm_ver:d.getUint32(end+7,true),
        ogm_known:u(end+11),ogm_occ:u(end+13),why:["ok","map_empty","pose_invalid","start_blocked",
        "search_no_path","path_rejected","outside","grid_error"][payload[end+15]] || "unknown"});
    }
    Object.assign(pose,{x:i(4),y:i(6),h:i(8)/100,speed:nav.v});
    navFrames++;
    lastNav=performance.now();
    logTail+=decoder.decode(payload.subarray(47,end));
    const parts=logTail.split("\n");
    logTail=parts.pop().slice(-2048);
    for (const line of parts) if (line.trim()) log(line.trim());
  }

  function syncSession() {
    const current = bridge.session();
    if (session !== current) {
      session = current;
      if (current) {
        const address = bridge.address();
        if (address !== deviceAddress) {
          deviceAddress = address;
          origin = null;
          nav = {};
          navFrames = 0;
          started = null;
          elapsed = 0;
          resetMap();
        }
      }
      boundary++;
      bench = false;
      buffer = new Uint8Array();
      logTail = "";
      lastRx = lastNav = -Infinity;
    }
  }

  function receive(encoded, fromSession) {
    syncSession();
    if (!session || fromSession !== session) return;
    const bytes=Uint8Array.from(atob(encoded), c=>c.charCodeAt(0));
    const next=new Uint8Array(buffer.length+bytes.length);
    next.set(buffer); next.set(bytes,buffer.length);
    let i=0;
    while (i+1<next.length) {
      if (next[i]!==170 || next[i+1]!==85) {i++; continue;}
      if (i+5>next.length) break;
      const type=next[i+2], size=next[i+3]+256*next[i+4];
      if (size>1024) {i++; continue;}
      if (i+size+6>next.length) break;
      let crc=0;
      for (let j=i+2;j<i+size+5;j++) crc^=next[j];
      if (crc!==next[i+size+5]) {errors++; i++; continue;}
      lastRx=performance.now();
      frames++;
      decode(type,next.subarray(i+5,i+5+size));
      i+=size+6;
    }
    buffer=next.slice(i);
  }

  const delay=ms=>new Promise(resolve=>setTimeout(resolve,ms));
  const connected=()=>session !== 0 && bridge.session() === session && performance.now()-lastRx<2000;
  const fresh=()=>connected() && performance.now()-lastNav<1500;
  function response(ok, data) { return {ok,status:ok?200:409,data}; }
  async function command(url, body) {
    syncSession();
    if (url==="/api/bench") {bench=body.on===true; return response(true,{});}
    if (url!=="/api/cmd") return response(false,{error:"平板版仅使用蓝牙串口"});
    const parsed=body.action==="raw"?checkCmd(body.text):null;
    if (body.action==="stop" || parsed?.line==="S") {
      stopVersion++;
      return bridge.write("S",session)?response(true,{sent:["S"]}):response(false,{error:"蓝牙断开，请用车端按键停车"});
    }
    if (!fresh() || !bench) return response(false,{error:"等小车遥测恢复，再打开台架控制"});
    if (busy) return response(false,{error:"上一条操作正在处理"});
    const token=stopVersion, linkToken=boundary, sent=[];
    const alive=()=>token===stopVersion && linkToken===boundary && fresh();
    function send(text) {
      if (!alive() || !bridge.write(text,session)) throw new Error("连接中断或操作已取消");
      sent.push(text);
    }
    async function waitFor(predicate, error) {
      const until=performance.now()+3000;
      while (alive() && performance.now()<until) {
        if (predicate()) return;
        await delay(25);
      }
      throw new Error(alive()?error:"连接中断或操作已取消");
    }
    busy=true;
    try {
      if (body.action==="start") {
        if (nav.run) throw new Error("请先停车");
        if (body.mode==="return") {
          if (!origin) throw new Error("还没有确认的出发起点");
          send("M "+origin.col+" "+origin.row);
        } else {
          const t=body;
          const [col,row]=t.start;
          const confirmed="[ui] start saved "+col+","+row+" heading "+t.heading;
          let lastAck="";
          originReply=line=>{if (line.startsWith("[ui] start saved ")||line.startsWith("[ui] start rejected:")) lastAck=line;};
          try {
            send("O "+col+" "+row+" "+t.heading);
            await waitFor(()=>lastAck===confirmed || lastAck.startsWith("[ui] start rejected:"),"小车没有确认起点");
            if (lastAck!==confirmed) throw new Error(lastAck);
          } finally { originReply=null; }
          origin=null;
          resetMap();
          let zeroed=false;
          originReply=line=>{if (line.startsWith("[enc] zeroed")) zeroed=true;};
          try {
            send("Z");
            await waitFor(()=>zeroed,"小车没有确认位姿已清零");
          } finally { originReply=null; }
          origin={col,row,heading:t.heading};
          send("M "+t.goal.join(" "));
        }
      } else if (body.action==="zero") {
        send("Z");
        origin=null;
        resetMap();
      } else if (body.action==="speed_query") {
        send("V");
      } else if (body.action==="speed") {
        const v=body.value;
        if (!Number.isInteger(v)||v<60||v>360) throw new Error("速度范围 60–360 mm/s");
        send("V "+v);
      } else if (parsed?.line && /^(P|\?|V(?: [1-9]\d{1,2})?|X [EI] [01])$/.test(parsed.line)) {
        if (nav.run && parsed.line.startsWith("X ")) throw new Error("停车后才能修改设置");
        send(parsed.line);
      } else {
        throw new Error("请使用发车、返程或清零按钮");
      }
      message={id:++record,t:new Date().toLocaleTimeString(),text:sent.join(" → "),st:"info",note:"已发送"};
      return response(true,{sent});
    } catch (error) {
      if (token!==stopVersion) return response(true,{aborted:true,sent});
      return response(false,{error:error.message,sent});
    } finally {busy=false;}
  }

  let originReply=null;
  function update() {
    syncSession();
    const linked=connected();
    renderMap();
    const [col,row]=readStart() || [4,5];
    const provisioned=origin || {col,row,heading:Number(document.getElementById("start-heading").value)};
    document.getElementById("btn-return").textContent=origin?"返程 → ("+origin.col+","+origin.row+")":"返程（保留地图）";
    document.getElementById("btn-return").title=origin?"保留地图并返回已确认起点":"先发车确认起点";
    onSnapshot({sim:false,pose,scan,trail,plan,start:provisioned,goal,ogm:{png:mapUrl,known,occ:occupied},
      link:{frames,data:dataFrames,crc:errors,bps:0,drops:0},link_up:linked,
      link_status:linked?"connected":bridge.status(),nav,nav_frames:navFrames,bench,seq_busy:busy,
      run_state:nav.run?"running":started!==null?"done":"idle",
      run_ms:nav.run && started!==null?performance.now()-started:elapsed,
      speed:{cruise,boot:288,min:60,max:360},btlog:lines,events:lines.slice(-4).map(escapeHtml),
      cmdlog:message?[message]:[],features:{available:fresh()&&!!(nav.flags&128),
        escape:!!(nav.flags&32),imu:!!(nav.flags&64)},icp:{available:false}});
    if (!origin || !fresh() || nav.run || busy) document.getElementById("btn-return").disabled=true;
    if (!fresh() || nav.run || busy) document.getElementById("btn-start").disabled=true;
    document.getElementById("conn").className=linked?"pill ok":"pill bad";
    document.getElementById("conn").textContent=linked?"蓝牙遥测 · "+frames+" 帧":
      bridge.status()==="connected"?"已开启串口 · 等待遥测":
      bridge.status()==="disconnected"?"请选择 HC-04":"正在连接 HC-04";
  }
  function escapeHtml(text) {
    return text.replace(/[&<>"']/g,c=>({"&":"&amp;","<":"&lt;",">":"&gt;",'"':"&quot;","'":"&#39;"})[c]);
  }
  return {receive,command,update,choose:()=>bridge.chooseDevice()};
})();
window.receiveRobotBytes=robot.receive;
robot.update();
document.getElementById("android-device").addEventListener("click",robot.choose);
setInterval(robot.update,200);

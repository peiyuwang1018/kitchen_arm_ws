(() => {
  const root = document.querySelector("#atlas");
  if (!root) return;
  const cn = document.documentElement.lang === "zh-CN", t = (a,b) => cn ? b : a;
  const svg = root.querySelector("svg"), rev = root.querySelector("select");
  const colors = {mount:"#485361",drive:"#b5562e",support:"#497cb0",aux:"#907098",ros:"#78659a",motion:"#a75829",open:"#78838c",power:"#ae504a",data:"#376898",signal:"#45816a"};
  const names = {mount:t("Mount / coupling","固定 / 联接"),drive:t("Torque","扭矩传递"),support:t("Bearing support","轴承支撑"),aux:t("Accessory","附件"),ros:t("ROS 2 on PC","上位机内 ROS 2"),motion:t("Linkage motion","机构传动"),open:t("Proposed connection","规划连接"),power:t("DC power","直流供电"),data:t("USB / CAN-FD","USB / CAN-FD"),signal:t("I/O signal","控制信号")};
  let kind="mechanical", selected="", scale=1, nodes=[], edges=[], frames=[];
  const el=(tag,props,txt) => {const e=document.createElementNS("http://www.w3.org/2000/svg",tag); Object.entries(props).forEach(([k,v])=>e.setAttribute(k,v)); if(txt) e.textContent=txt; return e;};
  function add(id,col,row,title,sub,note,page) {nodes.push({id,x:16+col*244,y:16+row*72,w:204,h:48,title,sub,note,page});}
  function wire(from,to,type,ends,label) {edges.push({from,to,type,ends,label});}
function model(six) {
    const centre = 390, motorX = 103, accessoryX = 644;
    let top = 6, previous;
    function part(id, x, y, w, h, title, note, page, role, group, sub = "") {
      nodes.push({id, x:x-w/2, y, w, h, title, sub, note, page, role, group});
    }
    function chain(id, type = "mount") {
      if (previous) wire(id, previous, type);
      previous = id;
    }
    function link(id, title, note, page = 8, type = "mount") {
      part(id, centre, top, 170, 26, title, note, page, "link");
      chain(id,type);
      top += 37;
    }
    function joint(id, title, children) {
      const frame = {id, title, top};
      frames.push(frame);
      for (const [partId, x, name, sub, note, page, role] of children) {
        part(partId, x, top+25, 148, 39, name, note, page, role, frame.id, sub);
      }
      top += 81;
    }
    function integrated(id, title, sub, note, page) {
      joint(id+"-assembly", title, [[id,centre,id.toUpperCase()+" "+t("actuator","执行器"),sub,note,page,"motor"]]);
      chain(id);
    }
    const pitch = t("Belt-driven joint","带传动关节"), integratedLabel = t("Integrated joint","集成关节");
    if (six) {
      joint("gripper-assembly",t("Parallel gripper","平行夹爪总成"),[
        ["servo",motorX,t("Position servo","位置舵机"),t("PWM input","PWM 输入"),t("One servo turns the horn. The Uno generates its command pulses.","单个舵机驱动摇臂转动，指令脉冲由 Uno 产生。"),null,"motor"],
        ["tool",centre,t("Crank–slider","曲柄滑块"),t("Horn and linkage","摇臂与连杆"),t("The horn acts as a crank. The linkage converts rotation into slider travel. The gripper frame mounts to Link 6.","舵机摇臂作为曲柄，连杆将转动转换为滑块位移。夹爪框架固定于连杆 6。"),null,"output"],
        ["fingers",accessoryX,t("Two fingers","双指"),t("Parallel travel","平行开合"),t("Both fingers share the drive. Calibrate their inside gap against the commanded pulse on the assembled mechanism.","两指共用一个驱动。装配后需标定指令脉宽与两指内侧间距。"),null,"link"]
      ]);
      wire("servo","tool","drive");wire("tool","fingers","motion");
      chain("tool");
      link("link6",t("Link 6","连杆 6"),t("Connects J6 output to the gripper frame.","连接第六轴输出与夹爪框架。"),null);
      integrated("j6","J6 · "+integratedLabel,"",t("Sixth wrist axis in the team's proposed assembly.","团队六轴方案中新增加的腕部关节。"),null);
    } else {
      link("tool",t("Utensil interface","厨具接口"),t("The course build demonstrated manual utensil exchange.","课程实物演示了手动换具。"),26);
    }
    link("link5",t("Link 5 · wrist","连杆 5 · 腕部"),t("Carries the terminal interface on the course arm.","课程版在此安装末端接口。"));
    integrated("j5","J5 · "+integratedLabel,"MA-p-40-10 · ID 15",t("The course wrist-roll drive rotates the end effector.","课程版腕部滚转执行器带动末端旋转。"),33);
    link("link4",t("Link 4","连杆 4"),t("Carries the wrist assembly on the output of J4.","安装在 J4 输出侧，承载腕部总成。"));
    joint("j4-assembly","J4 · "+pitch,[
      ["m4",motorX,t("J4 motor","J4 电机"),"MA-p-45-10 · ID 14",t("The motor sits nearer the elbow to reduce distal mass.","电机靠近肘部安装，以减少远端质量。"),16,"motor"],
      ["j4",centre,t("J4 output","J4 输出轴"),t("Wrist pitch","腕部俯仰"),t("The timing belt transfers torque to the wrist-pitch shaft.","同步带把扭矩送到腕部俯仰输出轴。"),16,"output"]
    ]);
    chain("j4");wire("m4","j4","drive",null,"HTD-3M");
    link("link3",t("Link 3 · forearm","连杆 3 · 前臂"),t("The forearm carries the motor mount and supports the J4 output shaft.","前臂承载电机座并支撑 J4 输出轴。"),8,"support");
    wire("link3","m4","mount","elbow");
    integrated("j3","J3 · "+integratedLabel,"MA-p-45-36 · ID 13",t("The integrated elbow pitches the forearm.","集成肘关节驱动前臂俯仰。"),33);
    link("link2",t("Link 2 · upper arm","连杆 2 · 上臂"),t("Connects shoulder output to the elbow.","连接肩部输出与肘关节。"));
    integrated("j2","J2 · "+integratedLabel,"MA-p-45-36 · ID 12",t("The shoulder actuator pitches the upper arm.","肩部执行器驱动上臂俯仰。"),33);
    link("link1",t("Link 1","连杆 1"),t("Connects the rotating base to the shoulder mount.","连接底座回转输出与肩关节安装座。"));
    joint("j1-assembly","J1 · "+pitch,[
      ["m1",motorX,t("J1 motor","J1 电机"),"MA-p-45-36 · ID 11",t("The offset motor drives the base pulley via a timing belt.","偏置电机经同步带驱动底座带轮。"),16,"motor"],
      ["j1",centre,t("J1 output shaft","J1 输出轴"),t("Base yaw","底座回转"),t("Bearings support the rotating output shaft on the base.","轴承将回转输出轴支撑在底座上。"),16,"output"],
      ["hollow",accessoryX,t("Hollow shaft","中空轴"),t("Cable routing","走线通道"),t("The five-axis harness passes through the 16 mm hollow passage.","五轴线束穿过直径 16 mm 的中空通道。"),33,"accessory"]
    ]);
    chain("j1");wire("m1","j1","drive",null,"HTD-5M");wire("j1","hollow","aux");
    part("base",centre,top,716,30,t("Base","底座"),six?t("Fixed bench in the research platform proposal.","研究平台计划采用固定台架。"):t("Mounts the arm on the course lift.","课程版底座安装在升降总成上。"),six?null:30,"link");
    chain("base","support");wire("base","m1","mount","baseMount");
    if (six) {
      const fingers=nodes.find(n=>n.id==="fingers");
      part("touch",accessoryX,fingers.y+62,148,28,t("FlexiTac · optional","FlexiTac · 可选"),t("A fingertip sensor under evaluation. Its electrical interface has not been selected.","正在评估的指尖触觉传感器，电气接口尚未选定。"),null,"accessory");
      wire("fingers","touch","aux");
      const y=frames.find(f=>f.id==="j3-assembly").top;
      frames.push({id:"accessories",title:t("Accessory examples","附件示例"),top:y});
      part("stopper",accessoryX,y+25,148,32,t("Mechanical stop","机械限位件"),t("A link-mounted stop is one option in the team's sketch.","结构草图列出在连杆上安装机械限位件的方案。"),null,"accessory","accessories");
      part("tensioner",accessoryX,y+65,148,32,t("Belt tensioner","同步带张紧件"),t("An accessory for adjusting belt tension. Its mounting point depends on the assembly.","用于调整同步带张力的附件，安装点取决于装配设计。"),null,"accessory","accessories");
    }
  }
  function electric(six) {
    const n=(id,c,r,en,zh,sub,a,b,page=33)=>add(id,c,r,t(en,zh),sub,t(a,b),page);
    n("supply",0,six?1:0,"Arm supply","机械臂电源","24 V DC","Course tests used an adjustable lab supply at 24 V.","五轴课程台架使用工作于 24 V 的可调电源。",36);
    n("pds",0,six?2:1,"Power distribution","PDS 配电","CTRL / PS / IC","Control, power-stage and isolated-converter modules distribute the arm bus.","控制模块、功率级与隔离变换器共同构成机械臂配电系统。",36);
    if (six) {
      n("host",1,0,"Host PC","上位机","Ubuntu 22.04 · ROS 2 Humble","The PC has separate USB connections to CANdle, the gripper Uno and the D435i. The gripper bridge runs on this PC.","PC 通过三条独立的 USB 连接分别接入 CANdle、夹爪 Uno 与 D435i。夹爪串口桥运行在这台 PC 上。",null);
      n("cam",0,0,"RealSense D435i","RealSense D435i","USB 3 · RGB-D / IMU","One USB 3 data cable runs directly to the PC. The RealSense ROS wrapper on the PC publishes the enabled streams.","一条 USB 3 数据线直连上位机。PC 上的 RealSense ROS 驱动发布已启用的数据流。",null);
    } else {
      n("host",1,0,"Host PC","上位机","Ubuntu 22.04","ROS 2 runs on the lab PC. In the course build two USB ports linked the arm and lift.","ROS 2 运行于实验室 PC。课程版分别用两个 USB 口连接机械臂和升降装置。",34);
      n("cam",2,0,"RealSense camera","RealSense 相机",t("External USB","外接 USB"),"The course perception experiment detected pots separately from motion control.","课程视觉实验独立检测锅具，检测框未接入运动控制闭环。",37);
    }
    n("candle",1,1,"CANdle","CANdle","USB → CAN-FD","Adapter between host commands and the shared actuator bus.","主机命令与共享执行器总线之间的适配器。");
    wire("supply","pds","power");wire("pds","candle","power",six?"side":null);wire("host","candle","data");wire("host","cam","data");
    n("motors",1,2,"J1 → J2 → J3 → J4 → J5","J1 → J2 → J3 → J4 → J5","MD20 · CAN 11–15","Five modules share one CAN-FD chain with termination at both ends. These are baseline addresses.","五台 MD20 共用两端终端匹配的 CAN-FD 链。图中为五轴基线地址。");
    wire("candle","motors","data");wire("pds","motors","power",six?null:"side");
    if(six) {
      n("j6",1,3,"Sixth drive","第六轴驱动",t("Wrist drive","腕部驱动"),"Confirm drive, address and termination layout when the new hardware is chosen.","待硬件定型后确认驱动器、地址及终端位置。",null);
      n("bridge",2,0,"Gripper serial bridge","夹爪串口桥",t("ROS 2 node on PC · planned","PC 上的 ROS 2 节点 · 规划"),"The planned node owns the serial port, translates ROS commands and timestamps the Uno replies.","规划中的节点独占串口，将 ROS 指令转成串口命令，并记录 Uno 回执的时间。",null);
      n("uno",2,1,"Arduino Uno","Arduino Uno",t("Compatible board · USB serial","兼容板 · USB 串口"),"USB carries serial data and powers the board. D9 supplies the servo control pulses in the bench example.","USB 提供串口通信与板卡电源。台架示例用 D9 输出舵机控制脉冲。",null);
      n("grip",2,2,"Gripper servo","夹爪舵机",t("3-wire position servo","三线位置舵机"),"Signal from Uno D9, power from the servo supply, and a shared ground reference. The horn drives both fingers.","信号来自 Uno D9，舵机独立供电并与 Uno 共地。摇臂驱动两指开合。",null);
      n("servo-power",2,3,"Servo supply","舵机电源",t("Regulated DC · shared GND","稳压直流 · 与 Uno 共地"),"Select voltage and current capacity from the actual servo datasheet. Keep the positive rail separate from Uno 5V and the arm bus.","按实物舵机手册选供电电压与电流容量。舵机电源正极与 Uno 5V、机械臂母线分开。",null);
      n("touch",0,3,"FlexiTac candidate","FlexiTac 候选",t("Optional · interface open","可选 · 接口评估中"),"Optional fingertip sensing. Its wiring will be added once an interface is selected.","可选的指尖触觉传感器。确定接口后再补充接线。",null);
      wire("motors","j6","open");wire("host","bridge","ros");wire("bridge","uno","data");wire("uno","grip","signal");wire("servo-power","grip","power");
    } else {
      n("lift",2,1,"Lift controller","升降控制器","Arduino / CNC Shield","The host sends serial position and homing requests over its separate USB port.","主机通过独立 USB 串口发送回零与位置请求。",34);
      n("low",2,2,"Lift supply","升降电源","12 V DC","Independent 12 V laboratory supply feeds the lift electronics.","升降装置使用独立 12 V 实验室电源。",36);
      n("drv",2,3,"Stepper drivers","步进驱动器","2 × DRV8825","The Arduino generates step and direction signals for two drivers.","Arduino 分别向两块驱动器发送步进和方向信号。",34);
      n("switch",0,3,"Lower limit switch","下限位开关",t("Homing input","回零输入"),"A lower-end microswitch provides the lift homing reference.","底部微动开关提供升降回零参考。",34);
      n("step",2,4,"Two lift motors","两台升降电机",t("Twin lead screws","双丝杠"),"Each driver operates one stepper. The course lift had no independent screw-position feedback.","每块驱动器独立驱动一台步进电机。课程版无单侧丝杠位置反馈。",34);
      wire("host","lift","data","side");wire("low","lift","power");wire("lift","drv","signal","right");wire("drv","step","power");wire("switch","lift","signal","channel");
    }
  }
  function path(a,b,ends) {
    const x=a.x+a.w/2,y=a.y+a.h/2,u=b.x+b.w/2,v=b.y+b.h/2;
    if(kind==="mechanical"){
      const boundary=(n,upper)=>n.group ? (upper?frames.find(f=>f.id===n.group).top:n.y+n.h+7) : n.y+(upper?0:n.h);
      if(ends==="baseMount")return "M "+u+" "+a.y+" V "+boundary(b,false);
      if(ends==="elbow")return "M "+a.x+" "+y+" H "+u+" V "+boundary(b,false);
      if(x===u)return "M "+x+" "+boundary(a,v<y)+" V "+boundary(b,y<v);
      return "M "+(a.x+a.w)+" "+y+" H "+b.x;
    }
    if(ends==="right")return "M "+(x+102)+" "+y+" h 15 V "+v+" H "+(u+102);
    if(ends==="channel")return "M "+x+" "+(y-24)+" v -12 H "+(u-116)+" V "+(v+13)+" H "+(u-102);
    if(ends==="side")return "M "+(x+Math.sign(u-x)*102)+" "+y+" H "+((x+u)/2)+" V "+v+" H "+(u-Math.sign(u-x)*102);
    if(x===u)return "M "+x+" "+(y+Math.sign(v-y)*24)+" V "+(v-Math.sign(v-y)*24);
    return "M "+(x+Math.sign(u-x)*102)+" "+y+" H "+(u-Math.sign(u-x)*102);
  }
  function inspect(id) {
    selected=id;
    const n=nodes.find(v=>v.id===id);
    root.querySelector("#part-title").textContent=[n.title,n.sub].filter(Boolean).join(" · ");
    root.querySelector("#part-note").textContent=n.note;
    const source=root.querySelector("#part-source");
    const suffix=cn?"_CN/":"/";
    source.hidden=false;
    if (n.page) {
      source.href="../semester-one"+suffix+"?page="+n.page+"#report-reader";
      source.textContent=t("Open report · PDF p. ","查看报告 · PDF 第 ")+n.page+(cn?" 页":"");
    } else if (n.id==="cam") {
      source.href="../hardware-resources"+suffix+"#usb-peripherals";
      source.textContent=t("D435i host checks","D435i 上位机检查");
    } else if (["servo","tool","fingers","bridge","uno","grip","servo-power"].includes(n.id)) {
      source.href="../gripper-servo"+suffix;
      source.textContent=t("Gripper wiring and jog test","夹爪接线与点动测试");
    } else {
      source.removeAttribute("href");
      source.hidden=true;
    }
    svg.querySelectorAll("[data-part]").forEach(g=>g.setAttribute("aria-pressed",String(g.dataset.part===id)));
    svg.querySelectorAll("[data-wire]").forEach(p=>p.classList.toggle("traced",p.dataset.wire.split(" ").includes(id)));
  }
  function resize(){svg.style.width=(scale*100)+"%";}
  function render() {
    const six=rev.value==="six";nodes=[];edges=[];frames=[];svg.replaceChildren();
    if(kind==="mechanical") model(six); else electric(six);
    svg.setAttribute("viewBox","0 0 "+(kind==="mechanical"?760:732)+" "+(Math.max(...nodes.map(n=>n.y+n.h))+12));
    root.querySelector("#drawing-title").textContent=(six?t("Six-axis proposal","六轴方案"):t("Five-axis course build","五轴课程实物"))+" / "+(kind==="mechanical"?t("mechanical assembly","机械总成"):t("power and communication","供电与通信"));
const partGroup = new Map();
    for (const frame of frames) {
      const members = nodes.filter(n => n.group === frame.id);
      const x = Math.min(...members.map(n => n.x))-12;
      const right = Math.max(...members.map(n => n.x+n.w))+12;
      const bottom = Math.max(...members.map(n => n.y+n.h))+7;
      const group = el("g",{role:"group","aria-label":frame.title,"data-assembly":frame.id});
      group.append(el("rect",{x,y:frame.top,width:right-x,height:bottom-frame.top,rx:2,class:"assembly-frame"}),
        el("text",{x:x+9,y:frame.top+16,class:"assembly-name"},frame.title));
      svg.append(group);partGroup.set(frame.id,group);
    }
    function drawWire(e,layer) {
      const a=nodes.find(n=>n.id===e.from),b=nodes.find(n=>n.id===e.to);
      const attrs={d:path(a,b,e.ends),fill:"none",stroke:colors[e.type],"stroke-width":1.6,"data-wire":e.from+" "+e.to};
      if(e.type==="open")attrs["stroke-dasharray"]="6 4";
      if(e.type==="drive")attrs["marker-end"]="url(#torque-arrow)";
      layer.append(el("path",attrs));
      if(e.label)layer.append(el("text",{x:(a.x+a.w+b.x)/2,y:a.y+a.h/2-5,class:"belt-label","text-anchor":"middle"},e.label));
    }
    const defs=el("defs",{}), marker=el("marker",{id:"torque-arrow",viewBox:"0 0 8 8",refX:8,refY:4,markerWidth:5,markerHeight:5,orient:"auto"});
    marker.append(el("path",{d:"M0 0 L8 4 L0 8 Z",fill:colors.drive}));defs.append(marker);svg.prepend(defs);
    for(const e of edges) {
      const a=nodes.find(n=>n.id===e.from),b=nodes.find(n=>n.id===e.to);
      drawWire(e,a.group && a.group===b.group?partGroup.get(a.group):svg);
    }
    for(const n of nodes){
      const layer=partGroup.get(n.group)||svg;
      const g=el("g",{tabindex:0,role:"button","aria-label":[n.title,n.sub].filter(Boolean).join(" · "),"data-part":n.id,"data-role":n.role||"electrical"});
      g.append(el("rect",{x:n.x,y:n.y,width:n.w,height:n.h,rx:n.role?2:6}));
      const middle=!!n.role, x=middle?n.x+n.w/2:n.x+12, anchor=middle?"middle":"start";
      g.append(el("text",{x,y:n.y+(n.sub?n.h/2-2:n.h/2+4),class:"part-name","text-anchor":anchor},n.title));
      if(n.sub)g.append(el("text",{x,y:n.y+n.h/2+12,class:"part-sub","text-anchor":anchor},n.sub));
      g.onclick=()=>inspect(n.id); g.onkeydown=e=>{if(["Enter"," "].includes(e.key)){e.preventDefault();inspect(n.id);}};layer.append(g);
    }
    const key=root.querySelector("#line-key"); key.replaceChildren();
    [...new Set(edges.map(e=>e.type))].forEach(type=>{const label=document.createElement("span"),line=document.createElement("i");line.style.borderColor=colors[type];if(type==="open")line.style.borderTopStyle="dashed";label.append(line,names[type]);key.append(label);});
    scale=1;resize();inspect(kind==="mechanical"?"j1":"motors");
  }
  root.querySelectorAll("[data-kind]").forEach(btn=>btn.onclick=()=>{kind=btn.dataset.kind;root.querySelectorAll("[data-kind]").forEach(b=>b.setAttribute("aria-pressed",String(b===btn)));render();});
  rev.onchange=render;root.querySelector("#fit").onclick=()=>{scale=1;resize();};
  root.querySelector("#zoom-in").onclick=()=>{scale=Math.min(2.5,scale+.25);resize();};
  root.querySelector("#zoom-out").onclick=()=>{scale=Math.max(.75,scale-.25);resize();};
  render();
})();

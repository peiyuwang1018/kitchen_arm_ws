(() => {
  const root = document.querySelector("#atlas");
  if (!root) return;
  const cn = document.documentElement.lang === "zh-CN", t = (a,b) => cn ? b : a;
  const svg = root.querySelector("svg"), rev = root.querySelector("select");
  const colors = {mount:"#485361",drive:"#b5562e",support:"#497cb0",aux:"#907098",open:"#78838c",power:"#ae504a",data:"#376898",signal:"#45816a"};
  const names = {mount:t("Mount / coupling","固定 / 联接"),drive:t("Torque","扭矩传递"),support:t("Bearing support","轴承支撑"),aux:t("Accessory","附件"),open:t("Interface TBD","接口待定"),power:t("DC power","直流供电"),data:t("USB / CAN-FD","USB / CAN-FD"),signal:t("I/O signal","控制信号")};
  let kind="mechanical", selected="", scale=1, nodes=[], edges=[];
  const el=(tag,props,txt) => {const e=document.createElementNS("http://www.w3.org/2000/svg",tag); Object.entries(props).forEach(([k,v])=>e.setAttribute(k,v)); if(txt) e.textContent=txt; return e;};
  function add(id,col,row,title,sub,note,page) {nodes.push({id,x:16+col*244,y:16+row*72,title,sub,note,page});}
  function wire(from,to,type,ends) {edges.push({from,to,type,ends});}
  function model(six) {
    const m=(id,col,row,en,zh,sub,note,cnNote,page=8)=>add(id,col,row,t(en,zh),sub,t(note,cnNote),page);
    const l=(id,r,en,zh,note,cnNote)=>m(id,1,r,en,zh,t("Structural member","结构件"),note,cnNote);
    m("tool",1,0,six?"Parallel gripper":"Utensil interface",six?"平行夹爪":"厨具接口",six?t("Selection open","待选型"):t("Tool exchange","换具"),six?"Flange, mass and actuation are open.":"The course build demonstrated manual exchange.",six?"法兰、质量和驱动方案待选。":"课程实物演示了手动换具。",six?null:26);
    let r=1;
    if(six) {
      l("link6",r++,"Link 6","连杆 6","Terminal link in the proposed serial chain.","规划串联链的末端连杆。");
      m("j6",1,r++,"J6 · integrated joint","J6 · 集成关节",t("Proposed actuator","执行器待定"),"The sketch adds a sixth joint. Model, axis, limits and CAN address await confirmation.","草图增加了第六轴。型号、轴向、限位和 CAN 地址均待确认。",null);
    }
    l("link5",r++,"Link 5 · wrist","连杆 5 · 腕部","Carries the terminal interface.","承载末端接口。");
    m("j5",1,r++,"J5 · wrist roll","J5 · 腕部滚转","MA-p-40-10 · ID 15","Course wrist-roll actuator. IDs shown identify the five-axis baseline.","课程版腕部滚转执行器。图中已有地址均取自五轴基线。",33);
    l("link4",r++,"Link 4","连杆 4","Carries the wrist assembly downstream of J4.","位于 J4 输出侧，支承腕部总成。");
    m("j4",1,r,"J4 · output","J4 · 输出端",t("Wrist pitch","腕部俯仰"),"The belt transmits wrist pitch from a proximally mounted motor.","同步带把近端安装的电机扭矩送到腕部俯仰输出端。");
    m("m4",0,r,"J4 · offset motor","J4 · 偏置电机","MA-p-45-10 · ID 14","Separate motor and output shaft reduce the mass carried near the wrist.","电机与输出轴分置，减少腕部负载。"); r++;
    l("link3",r++,"Link 3 · forearm","连杆 3 · 前臂","Supports the J4 motor mount and output bearings.","支承 J4 电机座与输出轴承。");
    m("j3",1,r++,"J3 · elbow","J3 · 肘关节","MA-p-45-36 · ID 13","Integrated elbow actuator positions the forearm.","集成式肘关节调节前臂位置。",33);
    l("link2",r++,"Link 2 · upper arm","连杆 2 · 上臂","Connects shoulder output to the elbow.","连接肩部输出与肘关节。");
    m("j2",1,r++,"J2 · shoulder","J2 · 肩关节","MA-p-45-36 · ID 12","The shoulder actuator pitches the upper arm.","肩部执行器驱动上臂俯仰。",33);
    l("link1",r++,"Link 1","连杆 1","Couples the rotating base output to the shoulder mount.","连接底座回转输出与肩关节安装座。");
    m("j1",1,r,"J1 · output shaft","J1 · 输出轴",t("Base yaw","底座回转"),"An offset belt drive preserves the hollow centre for the harness.","偏置带传动为线束留出中空通道。");
    m("m1",0,r,"J1 · base motor","J1 · 底座电机","MA-p-45-36 · ID 11","Base motor drives the output pulley via the timing belt.","底座电机经同步带驱动输出带轮。");
    m("hollow",2,r,"Hollow passage","中空走线孔",t("Cable routing","线束通道"),"The five-axis harness shares the 16 mm hollow passage.","五轴线束共用直径 16 mm 的中空通道。",33);r++;
    m("base",1,r,"Base","底座",six?t("Fixed bench · proposed","固定台架 · 规划"):t("Course assembly","课程装配"),six?"The learning platform is planned around a fixed base.":"Mounts the arm on the course lifting assembly.",six?"学习平台计划使用固定底座。":"课程版底座安装在升降总成上。");
    if(six){
      m("stopper",2,4,"Mechanical stop","机械限位件",t("Placement TBD","安装位置待定"),"The sketch lists a mechanical stop as a candidate link accessory. Location and travel are open.","草图将机械限位件列为连杆附件，具体位置和行程待定。",null);
      m("tensioner",2,6,"Belt tensioner","同步带张紧件",t("Placement TBD","安装位置待定"),"The sketch reserves a tensioning accessory. Its placement is still open.","草图预留张紧件，安装位置待定。",null);
      wire("link4","stopper","open","side");wire("j4","tensioner","open");
    }
    const spine=nodes.filter(n=>n.x===260);
    spine.slice(1).forEach((n,i)=>wire(n.id,spine[i].id,six&&["link6","j6"].includes(n.id)?"open":["base","link3"].includes(n.id)?"support":"mount"));
    wire("m1","j1","drive");wire("j1","hollow","aux");wire("m4","j4","drive");
    wire("base","m1","mount","side");wire("link3","m4","mount","side");
  }
  function electric(six) {
    const n=(id,c,r,en,zh,sub,a,b,page=33)=>add(id,c,r,t(en,zh),sub,t(a,b),page);
    n("supply",0,0,"Arm supply","机械臂电源","24 V DC","Course tests used an adjustable lab supply at 24 V.","五轴课程台架使用工作于 24 V 的可调电源。",36);
    n("pds",0,1,"Power distribution","PDS 配电","CTRL / PS / IC","Control, power-stage and isolated-converter modules distribute the arm bus.","控制模块、功率级与隔离变换器共同构成机械臂配电系统。",36);
    n("host",1,0,"Host PC","上位机","Ubuntu 22.04","ROS 2 runs on the lab PC. In the course build two USB ports linked the arm and lift.","ROS 2 运行于实验室 PC。课程版分别用两个 USB 口连接机械臂和升降装置。",34);
    n("candle",1,1,"CANdle","CANdle",t("USB → CAN-FD","USB → CAN-FD"),"Adapter between host commands and the shared actuator bus.","主机命令与共享执行器总线之间的适配器。");
    n("cam",2,0,"RealSense camera","RealSense 相机",t("External USB","外接 USB"),"The course perception experiment detected pots separately from motion control.","课程视觉实验独立检测锅具，检测框未接入运动控制闭环。",37);
    wire("supply","pds","power");wire("pds","candle","power");wire("host","candle","data");wire("host","cam","data");
    n("motors",1,2,"J1 → J2 → J3 → J4 → J5","J1 → J2 → J3 → J4 → J5","MD20 · CAN 11–15","Five modules share one CAN-FD chain with termination at both ends. These are baseline addresses.","五台 MD20 共用两端终端匹配的 CAN-FD 链。图中为五轴基线地址。");
    wire("candle","motors","data");wire("pds","motors","power","side");
    if(six) {
      n("j6",1,3,"Sixth drive","第六轴驱动",t("Model / ID TBD","型号 / 地址待定"),"Confirm drive, address and termination layout when the new hardware is chosen.","待硬件定型后确认驱动器、地址及终端位置。",null);
      n("grip",1,4,"Parallel gripper","平行夹爪",t("Interface TBD","接口待定"),"Power, control interface and mounting depend on the chosen gripper.","供电、控制接口与安装方式取决于夹爪选型。",null);
      n("touch",2,4,"FlexiTac candidate","FlexiTac 候选",t("Optional tactile sensor","可选触觉传感器"),"Candidate tactile observation for a future experiment. Interface is open.","后续实验的触觉观测候选，接口待定。",null);
      wire("motors","j6","open");wire("j6","grip","open");wire("grip","touch","open");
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
    const x=a.x+102,y=a.y+24,u=b.x+102,v=b.y+24;
    if(ends==="right")return "M "+(x+102)+" "+y+" h 15 V "+v+" H "+(u+102);
    if(ends==="channel")return "M "+x+" "+(y-24)+" v -12 H "+(u-116)+" V "+(v+13)+" H "+(u-102);
    if(ends==="side")return "M "+(x+Math.sign(u-x)*102)+" "+y+" H "+((x+u)/2)+" V "+v+" H "+(u-Math.sign(u-x)*102);
    if(x===u)return "M "+x+" "+(y+Math.sign(v-y)*24)+" V "+(v-Math.sign(v-y)*24);
    return "M "+(x+Math.sign(u-x)*102)+" "+y+" H "+(u-Math.sign(u-x)*102);
  }
  function inspect(id) {
    selected=id;
    const n=nodes.find(v=>v.id===id);
    root.querySelector("#part-title").textContent=n.title+" · "+n.sub;
    root.querySelector("#part-note").textContent=n.note;
    const source=root.querySelector("#part-source");
    source.hidden=!n.page;
    source.href="../semester-one"+(cn?"_CN":"")+"/?page="+n.page+"#report-reader";
    source.textContent=t("Open report · PDF p. ","查看报告 · PDF 第 ")+n.page+(cn?" 页":"");
    svg.querySelectorAll("[data-part]").forEach(g=>g.setAttribute("aria-pressed",String(g.dataset.part===id)));
    svg.querySelectorAll("[data-wire]").forEach(p=>p.classList.toggle("traced",p.dataset.wire.split(" ").includes(id)));
  }
  function resize(){svg.style.width=(scale*100)+"%";}
  function render() {
    const six=rev.value==="six";nodes=[];edges=[];svg.replaceChildren();
    if(kind==="mechanical") model(six); else electric(six);
    svg.setAttribute("viewBox","0 0 732 "+(Math.max(...nodes.map(n=>n.y))+64));
    root.querySelector("#drawing-title").textContent=(six?t("Six-axis proposal","六轴方案"):t("Five-axis course build","五轴课程实物"))+" / "+(kind==="mechanical"?t("mechanical assembly","机械总成"):t("power and communication","供电与通信"));
    for(const e of edges){
      const a=nodes.find(n=>n.id===e.from),b=nodes.find(n=>n.id===e.to);
      svg.append(el("path",{d:path(a,b,e.ends),fill:"none",stroke:colors[e.type],"stroke-width":2,"stroke-dasharray":e.type==="open"?"6 4":"none","data-wire":e.from+" "+e.to}));
    }
    for(const n of nodes){
      const g=el("g",{tabindex:0,role:"button","aria-label":n.title+" · "+n.sub,"data-part":n.id});
      g.append(el("rect",{x:n.x,y:n.y,width:204,height:48,rx:6}),el("text",{x:n.x+12,y:n.y+20,class:"part-name"},n.title),el("text",{x:n.x+12,y:n.y+36,class:"part-sub"},n.sub));
      g.onclick=()=>inspect(n.id); g.onkeydown=e=>{if(["Enter"," "].includes(e.key)){e.preventDefault();inspect(n.id);}};svg.append(g);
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

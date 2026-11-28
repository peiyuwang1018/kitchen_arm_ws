(() => {
  const root = document.querySelector("#reader");
  if (!root) return;
  const cn = document.documentElement.lang === "zh-CN";
  const words = (en, zh) => cn ? zh : en;
  const chapters = [
    [1,"Cover","封面"],[2,"Contents","目录"],[3,"1 · Abstract","1 · 摘要"],[4,"2 · Introduction","2 · 课题背景"],
    [6,"3 · Requirements","3 · 需求"],[8,"4 · Mechanical development","4 · 机械开发"],[23,"4.1.2 · Simulation","4.1.2 · 仿真"],
    [26,"4.2 · Tool change","4.2 · 换具机构"],[30,"4.3 · Lifting mechanism","4.3 · 升降机构"],[33,"5 · Electronics","5 · 电气系统"],
    [37,"6 · Software and perception","6 · 软件与感知"],[38,"6.2 · Control architecture","6.2 · 控制架构"],[45,"6.3 · Operator interface","6.3 · 操作面板"],
    [50,"7 · Tests and validation","7 · 测试与验证"],[55,"7.2 · Lift tests","7.2 · 升降测试"],[58,"7.3 · Requirements validation","7.3 · 需求验收"],
    [63,"8 · Discussion","8 · 讨论"],[65,"9 · Summary","9 · 总结"],[66,"Acknowledgements","致谢"],[67,"References","参考文献"],
    [69,"A.1 · MATLAB simulation","A.1 · MATLAB 仿真"],[89,"A.2 · Lift firmware","A.2 · 升降固件"],[93,"A.3 · Perception code","A.3 · 视觉程序"],[96,"A.4 · Control repository","A.4 · 控制仓库"]
  ];
  const select = root.querySelector("select"), input = root.querySelector("input");
  const image = root.querySelector("img"), source = image.parentElement;
  const previous = root.querySelector("#prev-page"), next = root.querySelector("#next-page");
  const details = root.querySelector("details"), transcript = details.querySelector(".transcript");
  const base = root.dataset.assets, cache = new Map();
  let current = 1;
  chapters.forEach(([page,en,zh]) => select.add(new Option(words(en,zh),page)));
  previous.setAttribute("aria-label",words("Previous page","上一页"));
  next.setAttribute("aria-label",words("Next page","下一页"));
  async function readText() {
    if (!details.open) return;
    const page = current, batch = Math.floor((page-1)/8)+1;
    transcript.textContent = words("Loading…","加载中…");
    try {
      if (!cache.has(batch)) {
        const r = await fetch(base+"transcript/"+String(batch).padStart(2,"0")+".json");
        if (!r.ok) throw Error();
        cache.set(batch,await r.json());
      }
      if (page === current) transcript.textContent = cache.get(batch)[(page-1)%8];
    } catch { if (page === current) transcript.textContent = words("Could not load page text. Reopen to retry.","原文加载失败，请收起后重试。"); }
  }
  function show(n, update) {
    current = Number.isInteger(n) && n >= 1 && n <= 96 ? n : 1;
    const section = chapters.filter(([page]) => page <= current).pop();
    select.value = section[0]; input.value = current;
    const src = base+"report/page-"+String(current).padStart(3,"0")+".jpg";
    image.src = src; source.href = src;
    image.alt = words("Original report, PDF page ","原报告 PDF 第 ")+current;
    previous.disabled = current === 1; next.disabled = current === 96;
    root.querySelector("#page-status").textContent = current+" / 96 · "+words(section[1],section[2]);
    if (update) {
      const url = new URL(location.href); url.searchParams.set("page",current); url.hash="report-reader"; history.replaceState(null,"",url);
    }
    if (update || location.hash === "#report-reader" || new URLSearchParams(location.search).has("page")) {
      document.querySelectorAll(".languages a").forEach(link => { const u=new URL(link.href); u.searchParams.set("page",current); u.hash="report-reader"; link.href=u; });
    }
    readText();
  }
  root.querySelectorAll("[hidden]").forEach(el=>el.hidden=false);
  select.onchange = () => show(Number(select.value),true);
  previous.onclick = () => show(current-1,true); next.onclick = () => show(current+1,true);
  root.querySelector("form").onsubmit = e => { e.preventDefault(); show(Number(input.value),true); };
  details.ontoggle = readText;
  show(Number(new URLSearchParams(location.search).get("page")),false);
})();

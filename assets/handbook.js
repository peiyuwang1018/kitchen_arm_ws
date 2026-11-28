const sidebar = document.querySelector(".side");
const menu = sidebar.querySelector(".menu");
const chapterLinks = Array.from(sidebar.querySelectorAll("[data-chapter]"));

const chinese = document.documentElement.lang === "zh-CN";
const labels = chinese
  ? { fallback: "按章节名称搜索", empty: "没有匹配的章节", copy: "复制", block: "复制代码块", copied: "已复制", select: "请选择文字复制" }
  : { fallback: "Find a chapter by title", empty: "No matching guides", copy: "Copy", block: "Copy code block", copied: "Copied", select: "Select text to copy" };

function followOldLink() {
  if (document.body.dataset.home !== "true") return;
  const oldId = location.hash.slice(1);
  const chapter = chapterLinks.find(link => link.dataset.legacy === oldId);
  if (chapter) location.replace(chapter.href);
}
followOldLink();
window.addEventListener("hashchange", followOldLink);

function showMenu(open) {
  sidebar.classList.toggle("js-closed", !open);
  menu.setAttribute("aria-expanded", String(open));
}
menu.hidden = false;
showMenu(false);
menu.addEventListener("click", () => showMenu(menu.getAttribute("aria-expanded") !== "true"));

const search = sidebar.querySelector(".search");
const query = search.querySelector("input");
const results = search.querySelector(".results");
const count = results.querySelector(".count");
const list = results.querySelector("ul");
let entries = chapterLinks.map(link => ({ title: link.textContent.trim(), url: link.href, text: "" }));
search.hidden = false;

function showMatches() {
  const words = query.value.trim().toLowerCase().split(/\s+/).filter(Boolean);
  results.hidden = !words.length;
  list.replaceChildren();
  if (!words.length) return;
  const matches = entries.filter(entry => {
    const text = (entry.title + " " + entry.text).toLowerCase();
    return words.every(word => text.includes(word));
  }).sort((a, b) => {
    const score = entry => words.filter(word => entry.title.toLowerCase().includes(word)).length;
    return score(b) - score(a);
  });
  if (chinese) count.textContent = matches.length ? `找到 ${matches.length} 篇` : labels.empty;
  else count.textContent = matches.length ? matches.length + (matches.length === 1 ? " guide" : " guides") : labels.empty;
  for (const entry of matches) {
    const item = document.createElement("li");
    const link = document.createElement("a");
    link.href = entry.url;
    link.textContent = entry.title;
    item.append(link);
    list.append(item);
  }
}
fetch(document.body.dataset.index)
  .then(response => {
    if (!response.ok) throw Error("Search index unavailable");
    return response.json();
  })
  .then(index => { entries = index.filter(entry => entry.lang === document.documentElement.lang); showMatches(); })
  .catch(() => { query.placeholder = labels.fallback; });
query.addEventListener("input", showMatches);
document.addEventListener("keydown", event => {
  if (event.key === "Escape" && sidebar.contains(document.activeElement)) {
    query.value = ""; showMatches();
    if (matchMedia("(max-width:760px)").matches) { showMenu(false); menu.focus(); }
    else query.blur();
  }
  if (event.key === "/" && !event.metaKey && !event.ctrlKey && !event.altKey && !event.target.closest("input, textarea, [contenteditable=true]")) {
    event.preventDefault();
    if (matchMedia("(max-width:760px)").matches) showMenu(true);
    query.focus();
  }
});
if (navigator.clipboard) {
  for (const block of document.querySelectorAll(".prose div.highlighter-rouge")) {
    const code = block.querySelector("pre code");
    if (!code) continue;
    block.classList.add("with-copy");
    const button = document.createElement("button");
    button.type = "button";
    button.className = "copy";
    button.textContent = labels.copy;
    button.setAttribute("aria-label", labels.block);
    button.setAttribute("aria-live", "polite");
    button.addEventListener("click", async () => {
      try {
        await navigator.clipboard.writeText(code.textContent);
        button.textContent = labels.copied;
      } catch { button.textContent = labels.select; }
      setTimeout(() => { button.textContent = labels.copy; }, 1800);
    });
    block.prepend(button);
  }
}

"use strict";

const mast = document.querySelector(".mast");
const menu = mast.querySelector(".menu");
const links = [...mast.querySelectorAll("nav a")];

function setMenu(open) {
  mast.classList.toggle("open", open);
  menu.setAttribute("aria-expanded", String(open));
}

menu.addEventListener("click", () => setMenu(!mast.classList.contains("open")));
document.addEventListener("click", event => {
  if (!menu.contains(event.target)) setMenu(false);
});
document.addEventListener("keydown", event => {
  if (event.key === "Escape" && mast.classList.contains("open")) {
    setMenu(false);
    menu.focus();
  }
});

function markSection() {
  mast.classList.toggle("scrolled", window.scrollY > 35);
  const atEnd = window.innerHeight + window.scrollY >= document.body.scrollHeight - 2;
  // 页面末尾两个入口可能共享同一滚动位置，优先保留访客点击的目标。
  let current = "#vision";
  for (const link of links) {
    if (document.querySelector(link.hash).getBoundingClientRect().top <= 85) {
      current = link.hash;
    }
  }
  if (atEnd) {
    current = location.hash === "#roadmap" ? "#roadmap" : "#developers";
  }
  for (const link of links) {
    if (link.hash === current) link.setAttribute("aria-current", "location");
    else link.removeAttribute("aria-current");
  }
}

window.addEventListener("scroll", markSection, { passive: true });
window.addEventListener("resize", markSection);
window.addEventListener("hashchange", markSection);
markSection();

const photos = [...document.querySelectorAll(".panorama img")];
const scenes = [...document.querySelectorAll(".frames button")];
const heading = document.querySelector("h1");
const caption = document.querySelector(".caption");
const stories = [
  [heading.textContent, caption.textContent],
  ["飞到云端", "当小路消失在山脊，灵伴会展开旋翼。镜头从身后缓缓升起，拍到你脚下蜿蜒的来路。"],
  ["结伴同行", "几只灵伴可以拼成一台更大的机器人。各自转动镜头，同时记录水边的脚步、表情和远处的瀑布。"],
];
let scene = 0;

function showScene(index) {
  scene = (index + scenes.length) % scenes.length;
  scenes.forEach((button, i) => {
    button.setAttribute("aria-pressed", String(i === scene));
    photos[i].classList.toggle("shown", i === scene);
    photos[i].setAttribute("aria-hidden", String(i !== scene));
  });
  [heading.textContent, caption.textContent] = stories[scene];
}

scenes.forEach((button, index) => button.addEventListener("click", () => showScene(index)));
for (const button of document.querySelectorAll(".arrows button")) {
  button.addEventListener("click", () => showScene(scene + Number(button.dataset.step)));
}

const models = [...document.querySelectorAll(".models button")];
const command = document.querySelector("#demo");
const note = document.querySelector("#command-note");
const copy = document.querySelector("#copy");
const cartpoleCommand = command.textContent;
const cartpoleNote = note.textContent;

function showTask(button) {
  for (const option of models) {
    option.setAttribute("aria-pressed", String(option === button));
    document.getElementById(option.getAttribute("aria-controls")).hidden = option !== button;
  }
  const task = button.getAttribute("aria-controls");
  command.textContent = task === "cartpole" ? cartpoleCommand :
    `python -m robot_control_lab demo --task ${task} --out runs/${task}-01`;
  note.textContent = task === "cartpole" ? cartpoleNote :
    "安装项目（pip install \".[linear]\"）后可直接运行。每次运行请指定新的输出目录。";
  copy.textContent = "复制命令";
  markSection();
}

models.forEach(button => button.addEventListener("click", () => showTask(button)));

copy.addEventListener("click", async () => {
  const text = command.textContent;
  try {
    await navigator.clipboard.writeText(text);
    if (text === command.textContent) copy.textContent = "已复制";
  } catch {
    // 本地文件或没有剪贴板权限时，选中文本供手动复制。
    if (text !== command.textContent) return;
    const range = document.createRange();
    range.selectNodeContents(command);
    const selection = window.getSelection();
    selection.removeAllRanges();
    selection.addRange(range);
    copy.textContent = "请手动复制";
  }
});

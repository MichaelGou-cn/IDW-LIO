const picker = document.querySelector(".demo-picker");
const demoTabs = Array.from(picker.querySelectorAll(".demo-option")).map((tab) => ({
  tab,
  panel: document.getElementById(tab.hash.slice(1)),
}));

function selectDemo(selected) {
  for (const { tab, panel } of demoTabs) {
    const active = tab === selected.tab;
    tab.setAttribute("aria-selected", String(active));
    tab.tabIndex = active ? 0 : -1;
    panel.hidden = !active;

    if (!active) panel.querySelector("video").pause();
  }
}

function demoFromHash() {
  return demoTabs.find(({ tab }) => tab.hash === window.location.hash);
}

picker.setAttribute("role", "tablist");
picker.setAttribute("aria-orientation", "vertical");

for (const [index, demo] of demoTabs.entries()) {
  const { tab, panel } = demo;
  tab.setAttribute("role", "tab");
  tab.setAttribute("aria-controls", panel.id);
  panel.setAttribute("role", "tabpanel");
  panel.setAttribute("aria-labelledby", tab.id);

  const video = panel.querySelector("video");
  const playButton = panel.querySelector(".player-start");
  video.controls = false;
  playButton.hidden = false;

  playButton.addEventListener("click", () => {
    playButton.hidden = true;
    video.controls = true;
    video.focus();
    video.play().catch(() => {
      if (panel.hidden || video.error) return;
      video.controls = false;
      playButton.hidden = false;
      playButton.focus();
    });
  });

  tab.addEventListener("click", (event) => {
    if (event.ctrlKey || event.metaKey || event.shiftKey || event.altKey) return;
    event.preventDefault();
    selectDemo(demo);
    if (window.location.hash !== tab.hash) {
      window.history.replaceState(null, "", tab.hash);
    }
  });

  tab.addEventListener("keydown", (event) => {
    const next = {
      ArrowUp: (index - 1 + demoTabs.length) % demoTabs.length,
      ArrowDown: (index + 1) % demoTabs.length,
      Home: 0,
      End: demoTabs.length - 1,
    }[event.key];

    if (event.key === " ") {
      event.preventDefault();
      tab.click();
    } else if (Number.isInteger(next)) {
      event.preventDefault();
      const target = demoTabs[next];
      target.tab.focus();
      target.tab.click();
    }
  });
}

selectDemo(demoFromHash() ?? demoTabs[0]);
window.addEventListener("hashchange", () => {
  const selected = demoFromHash();
  if (selected) selectDemo(selected);
});

let copyReset;
const copyButton = document.querySelector("[data-copy]");
const commands = document.getElementById(copyButton.dataset.copy);
copyButton.hidden = false;

copyButton.addEventListener("click", async () => {
  window.clearTimeout(copyReset);

  try {
    await navigator.clipboard.writeText(commands.textContent);
    copyButton.textContent = "Copied";
  } catch {
    const selection = window.getSelection();
    const range = document.createRange();
    range.selectNodeContents(commands);
    selection.removeAllRanges();
    selection.addRange(range);
    copyButton.textContent = "Commands selected";
  }

  copyReset = window.setTimeout(() => {
    copyButton.textContent = "Copy commands";
  }, 2200);
});

const pagesOwner = /^([a-z0-9-]+)\.github\.io$/i.exec(window.location.hostname);
const pagesRepo = window.location.pathname.split("/")[1];

if (pagesOwner && /^[a-z0-9_.-]+$/i.test(pagesRepo)) {
  const source = document.querySelector("[data-github-repository]");
  source.href = `https://github.com/${pagesOwner[1]}/${pagesRepo}`;
  source.hidden = false;
}

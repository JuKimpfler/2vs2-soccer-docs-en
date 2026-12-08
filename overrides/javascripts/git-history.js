/*
 * Change history: renders the generated JSON files
 * (docs/diagrams/historie-<project>.json) as two separate Git graphs
 * (Teensy / ESP32) with GitGraph.js. Author per color (dot + legend) and text.
 */
(function () {
  "use strict";

  var PALETTE = [
    "#ef5350", "#42a5f5", "#66bb6a", "#ffa726", "#ab47bc", "#26c6da",
    "#ffca28", "#ec407a", "#7e57c2", "#9ccc65", "#5c6bc0", "#ff7043",
  ];
  var UNKNOWN_COLOR = "#9e9e9e";
  var cache = {};

  function createGitgraphFn() {
    return (window.GitgraphJS && window.GitgraphJS.createGitgraph) || window.createGitgraph;
  }

  function colorFor(author) {
    if (!author || author === "unknown") {
      return UNKNOWN_COLOR;
    }
    var h = 0;
    for (var i = 0; i < author.length; i++) {
      h = (h * 31 + author.charCodeAt(i)) >>> 0;
    }
    return PALETTE[h % PALETTE.length];
  }

  function isDark() {
    return document.body.getAttribute("data-md-color-scheme") === "slate";
  }

  function fgColor() {
    return isDark() ? "#e0e0e0" : "#2b2b2b";
  }

  function renderLegend(container, authors) {
    var names = Object.keys(authors);
    if (!names.length) {
      return;
    }
    var legend = document.createElement("div");
    legend.className = "gitgraph-legend";
    names.sort(function (a, b) { return a.localeCompare(b, "en"); });
    names.forEach(function (name) {
      var item = document.createElement("span");
      item.className = "gitgraph-legend-item";
      var dot = document.createElement("span");
      dot.className = "gitgraph-legend-dot";
      dot.style.background = authors[name];
      item.appendChild(dot);
      item.appendChild(document.createTextNode(name));
      legend.appendChild(item);
    });
    container.appendChild(legend);
  }

  function renderGraph(container, data) {
    var create = createGitgraphFn();
    if (!create) {
      container.textContent = "GitGraph.js could not be loaded - see the table below as a fallback.";
      return;
    }
    container.innerHTML = "";

    var scroll = document.createElement("div");
    scroll.className = "gitgraph-scroll";
    var graphHost = document.createElement("div");
    scroll.appendChild(graphHost);
    container.appendChild(scroll);

    var gitgraph = create(graphHost, {
      template: window.GitgraphJS.templateExtend("metro", {
        colors: ["#9e9e9e", "#b5b5b5", "#8a8a8a", "#c0c0c0"],
        branch: {
          lineWidth: 2,
          spacing: 22,
          label: { font: "9px sans-serif" },
        },
        commit: {
          spacing: 26,
          dot: { size: 7 },
          message: { displayHash: true, displayAuthor: false, font: "10px sans-serif" },
        },
      }),
    });
    var master = gitgraph.branch("master");
    var branchObjs = { master: master };
    var authors = {};
    function targetFor(c) {
      var name = c.branch || "master";
      if (!branchObjs[name]) {
        var base = branchObjs[c.fork_from || "master"] || master;
        branchObjs[name] = base.branch(name);
      }
      return branchObjs[name];
    }
    function commitOptions(c) {
      var author = c.author || "unknown";
      authors[author] = colorFor(author);
      var subject = c.subject || c.hash || "";
      if (author !== "unknown") {
        subject += "  ·  " + author;
      }
      return {
        subject: subject,
        author: author === "unknown" ? undefined : author,
        hash: c.hash || undefined,
        style: {
          color: authors[author],
          dot: { color: authors[author] },
          message: { color: fgColor() },
        },
      };
    }
    data.commits.forEach(function (c) {
      var target = targetFor(c);
      var srcName = c.merge_from;
      if (srcName && srcName !== (c.branch || "master")) {
        var src = branchObjs[srcName];
        if (!src) {
          src = master.branch(srcName);
          branchObjs[srcName] = src;
        }
        target.merge({ branch: src, commitOptions: commitOptions(c) });
      } else {
        target.commit(commitOptions(c));
      }
    });
    renderLegend(container, authors);

    if (data.older_until) {
      var note = document.createElement("p");
      note.className = "gitgraph-note";
      note.textContent = "Older commits up to " + data.older_until + " not shown.";
      container.appendChild(note);
    }
    var link = document.createElement("p");
    link.className = "gitgraph-note";
    var a = document.createElement("a");
    a.href = data.repo_url;
    a.textContent = "Full history on GitLab";
    a.target = "_blank";
    a.rel = "noopener";
    link.appendChild(a);
    container.appendChild(link);
  }

  function showError(container) {
    container.innerHTML = "";
    var note = document.createElement("p");
    note.className = "gitgraph-note";
    note.textContent = "History could not be loaded - see the table below as a fallback.";
    container.appendChild(note);
  }

  function renderAll() {
    var containers = document.querySelectorAll(".gitgraph-container");
    if (!containers.length) {
      return;
    }
    Array.prototype.forEach.call(containers, function (container) {
      var src = container.getAttribute("data-src");
      if (!src) {
        return;
      }
      if (cache[src]) {
        renderGraph(container, cache[src]);
        return;
      }
      container.innerHTML = "";
      var note = document.createElement("p");
      note.className = "gitgraph-note";
      note.textContent = "Loading history \u2026";
      container.appendChild(note);
      fetch(src, { credentials: "same-origin" })
        .then(function (resp) {
          if (!resp.ok) {
            throw new Error(String(resp.status));
          }
          return resp.json();
        })
        .then(function (data) {
          cache[src] = data;
          renderGraph(container, data);
        })
        .catch(function () {
          showError(container);
        });
    });
  }

  document$.subscribe(renderAll);

  if (window.MutationObserver) {
    new MutationObserver(renderAll).observe(document.body, {
      attributes: true,
      attributeFilter: ["data-md-color-scheme"],
    });
  }
})();

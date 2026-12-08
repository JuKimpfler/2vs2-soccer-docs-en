/* UML diagrams: "download SVG" button below every rendered Mermaid diagram. */
document$.subscribe(function () {
  document.querySelectorAll(".mermaid > svg").forEach(function (svg) {
    if (svg.parentElement.querySelector(".uml-actions")) {
      return;
    }
    var actions = document.createElement("div");
    actions.className = "uml-actions";

    var btn = document.createElement("button");
    btn.type = "button";
    btn.className = "md-button md-button--primary";
    btn.textContent = "\u2b07 Download SVG";
    btn.addEventListener("click", function () {
      var clone = svg.cloneNode(true);
      clone.setAttribute("xmlns", "http://www.w3.org/2000/svg");
      clone.removeAttribute("height");
      var width = svg.getAttribute("width");
      if (!width) {
        var box = svg.getBBox();
        clone.setAttribute("width", Math.ceil(box.width) + "px");
        clone.setAttribute("height", Math.ceil(box.height) + "px");
      }
      var xml =
        '<?xml version="1.0" encoding="UTF-8"?>\n' +
        new XMLSerializer().serializeToString(clone);
      var blob = new Blob([xml], { type: "image/svg+xml;charset=utf-8" });
      var name =
        document.title.replace(/[^\w\u00c0-\u024f\- ]+/g, "").trim().replace(/\s+/g, "-").toLowerCase() ||
        "diagram";
      var a = document.createElement("a");
      a.href = URL.createObjectURL(blob);
      a.download = name + ".svg";
      document.body.appendChild(a);
      a.click();
      a.remove();
      URL.revokeObjectURL(a.href);
    });

    actions.appendChild(btn);
    svg.insertAdjacentElement("afterend", actions);
  });
});

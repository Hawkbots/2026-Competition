// HawkBots Printing // FRC 4619 — small progressive enhancements.
(() => {
  const reduceMotion = window.matchMedia("(prefers-reduced-motion: reduce)").matches;

  // Mobile nav toggle
  const toggle = document.querySelector(".nav__toggle");
  const links = document.getElementById("nav-links");
  toggle.addEventListener("click", () => {
    const open = links.classList.toggle("open");
    toggle.setAttribute("aria-expanded", String(open));
  });
  links.addEventListener("click", (e) => {
    if (e.target.tagName === "A") {
      links.classList.remove("open");
      toggle.setAttribute("aria-expanded", "false");
    }
  });

  // Reveal sections on scroll
  const reveals = document.querySelectorAll(".reveal");
  if (reduceMotion || !("IntersectionObserver" in window)) {
    reveals.forEach((el) => el.classList.add("visible"));
  } else {
    const io = new IntersectionObserver(
      (entries) => entries.forEach((entry) => {
        if (entry.isIntersecting) {
          entry.target.classList.add("visible");
          io.unobserve(entry.target);
        }
      }),
      { threshold: 0.12 }
    );
    reveals.forEach((el) => io.observe(el));
  }

  // Glitch the title on hover and at random intervals
  const glitch = document.querySelector(".glitch");
  if (glitch && !reduceMotion) {
    const fire = () => {
      glitch.classList.remove("is-glitching");
      void glitch.offsetWidth; // restart animation
      glitch.classList.add("is-glitching");
    };
    glitch.addEventListener("mouseenter", fire);
    glitch.addEventListener("animationend", () => glitch.classList.remove("is-glitching"));
    const loop = () => {
      fire();
      setTimeout(loop, 2500 + Math.random() * 3500);
    };
    setTimeout(loop, 1200);
  }

  // "Order a Shirt/Hoodie" buttons preselect the item in the order form
  const itemSelect = document.getElementById("f-item");
  document.querySelectorAll("[data-item]").forEach((btn) => {
    btn.addEventListener("click", () => { if (itemSelect) itemSelect.value = btn.dataset.item; });
  });

  // Order form: build a readable email instead of a raw form post
  const form = document.getElementById("order-form");
  if (form) {
    form.addEventListener("submit", (e) => {
      e.preventDefault();
      if (!form.reportValidity()) return;
      const d = new FormData(form);
      const subject = `HawkBots Printing order: ${d.get("item")} x${d.get("quantity")}`;
      const body = `Name: ${d.get("name")}\nItem: ${d.get("item")}\nQuantity: ${d.get("quantity")}\n\n${d.get("message")}`;
      window.location.href = `mailto:ovhsrobotics@gmail.com?subject=${encodeURIComponent(subject)}&body=${encodeURIComponent(body)}`;
    });
  }
})();

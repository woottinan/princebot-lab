// แสดงปีปัจจุบันใน footer
document.getElementById("year").textContent = new Date().getFullYear();

// ===== simPicker =====
function openSimPicker(e) {
  if (e) e.preventDefault();
  document.getElementById("simPickerOverlay").classList.add("open");
}
function closeSimPicker() {
  document.getElementById("simPickerOverlay").classList.remove("open");
}
document.addEventListener("DOMContentLoaded", function () {
  var overlay = document.getElementById("simPickerOverlay");
  if (!overlay) return;
  overlay.addEventListener("click", function (e) {
    if (e.target === overlay) closeSimPicker();
  });
});

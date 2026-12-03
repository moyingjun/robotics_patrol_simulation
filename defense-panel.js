const style = document.createElement("link");
style.rel = "stylesheet";
style.href = "/defense.css";
document.head.append(style);

const panel = document.getElementById("round-session");
if (panel) {
  const navigation = document.createElement("div");
  navigation.className = "defense-nav";
  const guide = document.createElement("details");
  guide.className = "defense-guide";
  guide.innerHTML = `<summary>巡检导览</summary>
<div class="defense-guide-body">
<p><strong>怎么巡</strong> 预览路线，确认开始。机器人到站采集，核对货位与货箱，最后返回 HOME。</p>
<p><strong>怎么看</strong> 货架底色表示分类，货位符号表示核验结果。地图上可切换实际轨迹、全局路线和 MPPI 轨迹。</p>
<p class="defense-racks"><span class="rack-key rack-a">A 日用家居</span><span class="rack-key rack-b">B 办公用品</span>
<span class="rack-key rack-c">C 工具耗材</span><span class="rack-key rack-d">D 常温食品</span></p>
</div>`;
  const gallery = document.createElement("a");
  gallery.href = "/guide/";
  gallery.target = "_blank";
  gallery.rel = "noopener";
  gallery.textContent = "货物图鉴";
  navigation.append(guide, gallery);
  panel.prepend(navigation);
}

/* 网页预览和 Pages 生成器共用。与 geometry.py 对应，角度用 rad，位置用 mm。 */
"use strict";
const ChassisGeometry = (() => {
  const {PI, sin, cos, tan, hypot, abs} = Math;
  const round = (v, scale) => Math.floor(v * scale + 0.5) / scale;

  // 返回轮心、主动滚动方向和滚子偏角，顺序与电机绑定一致。
  function placements(c) {
    if (c.layout === "custom") return c.wheels;
    if (c.layout === "mecanum4") {
      const x = c.track_mm/2, y = c.wheelbase_mm/2;
      return [[-x,y,-1], [x,y,1], [x,-y,-1], [-x,-y,1]].map(([x_mm,y_mm,side]) =>
        ({x_mm,y_mm,angle_rad:PI/2,roller_rad:side*PI/4}));
    }
    const a = c.mount_angle_rad ?? (c.layout === "omni3" ? 0 : PI/4);
    const angles = c.layout === "omni3" ? [a,a+2*PI/3,a+4*PI/3] : [a,PI-a,PI+a,-a];
    return angles.map(angle_rad => ({x_mm:c.wheel_distance_mm*sin(angle_rad),
      y_mm:-c.wheel_distance_mm*cos(angle_rad),angle_rad,roller_rad:0}));
  }

  function wheelRows(c) {
    const centers = placements(c);
    let span = 0;
    const rows = centers.map(({x_mm:x,y_mm:y,angle_rad:a,roller_rad=0}, i) => {
      if (centers.slice(0,i).some(w => hypot(x-w.x_mm,y-w.y_mm) < 0.001))
        throw new Error("轮心不能重合，请核对坐标和安装角");
      span = Math.max(span,abs(x),abs(y));
      const kx = round(cos(a)-tan(roller_rad)*sin(a),1e9);
      const ky = round(sin(a)+tan(roller_rad)*cos(a),1e9);
      const arm = ["custom","mecanum4"].includes(c.layout) ? round(x*ky-y*kx,1e6) : c.wheel_distance_mm;
      return [kx,ky,arm];
    });
    // 检查任意三个轮位是否可区分 X、Y 和旋转，对尺寸做无量纲化。
    function independent(a,b,c) {
      const det = a[0]*(b[1]*c[2]-b[2]*c[1]) - a[1]*(b[0]*c[2]-b[2]*c[0])
                + a[2]*(b[0]*c[1]-b[1]*c[0]);
      return abs(det) > 1e-5*span*[a,b,c].reduce((s,r)=>s*hypot(r[0],r[1]),1);
    }
    for (let i=0;i<rows.length-2;i++)
      for (let j=i+1;j<rows.length-1;j++)
        for (let k=j+1;k<rows.length;k++)
          if (independent(rows[i],rows[j],rows[k])) return rows;
    throw new Error("轮位或角度退化，无法独立实现 X、Y 平移和旋转");
  }
  return {placements,wheelRows};
})();
if (typeof module!=="undefined") module.exports=ChassisGeometry;

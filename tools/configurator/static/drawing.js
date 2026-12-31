/* 仅负责显示，预设缩略图与俯视图使用解算器相同的轮心和角度。 */
"use strict";

function layoutThumbnail(key) {
  const count=wheelCount(key);
  const c=layoutConfig(null,key,Array.from({length:count},()=>({})));
  const points=ChassisGeometry.placements(c);
  const factor=12/Math.max(...points.flatMap(p=>[Math.abs(p.x_mm),Math.abs(p.y_mm)]));
  const shape=points.map(p=>{
    const x=p.x_mm*factor,y=-p.y_mm*factor,a=-p.angle_rad*180/Math.PI;
    return `<path d="M0 0L${x} ${y}" stroke-width="2.6" opacity=".48"/>
      <g transform="translate(${x} ${y}) rotate(${a})">
       <rect x="-7" y="-3.2" width="14" height="6.4" rx="2" fill="currentColor" stroke="none"/>
       ${p.roller_rad?`<path stroke="white" stroke-width=".9" transform="skewX(${p.roller_rad*180/Math.PI})" d="M-3-2V2M0-2V2M3-2V2"/>`:""}
      </g>`;
  }).join("");
  const center=key.startsWith("custom")?'<path d="M-4 0H4M0-4V4" stroke-width="2"/>':
    '<rect x="-5" y="-5" width="10" height="10" rx="2" fill="currentColor" stroke="none"/>';
  return `<svg aria-hidden="true" viewBox="-21 -21 42 42">${shape}${center}</svg>`;
}

// 将轮心相对旋转中心等比缩放，轮体和支架为示意。避免异常轮距使编号消失。
function chassisDrawing(c,large=false) {
  const poses=ChassisGeometry.placements(c);
  const id=large?"detail":"plan";
  const xs=poses.map(p=>p.x_mm), ys=poses.map(p=>-p.y_mm);
  const sx=Math.max(...xs,0)-Math.min(...xs,0), sy=Math.max(...ys,0)-Math.min(...ys,0);
  const zoom=Math.min(188/Math.max(sx,1),166/Math.max(sy,1));
  const ox=-(Math.max(...xs,0)+Math.min(...xs,0))*zoom/2;
  const oy=-(Math.max(...ys,0)+Math.min(...ys,0))*zoom/2;
  const bolts=(x,y)=>`<circle cx="${x}" cy="${y}" r="2.3" fill="#f6faff" stroke="#7188a9" stroke-width=".9"/>
     <circle cx="${x}" cy="${y}" r="1" fill="#4d607c"/>`;
  const supports=[],wheels=[];
  poses.forEach((p,i)=>{
    const x=xs[i]*zoom,y=ys[i]*zoom, len=Math.hypot(x,y);
    const a=-p.angle_rad*180/Math.PI, roller=(p.roller_rad||0)*180/Math.PI;
    const size=Math.max(.68,Math.min(1.12,(c.wheels[i].radius_mm||c.wheel_radius_mm)*zoom/25));
    const angle=Math.atan2(y,x)*180/Math.PI;
    const lx=(x+ox<-.01?-1:1)*54;
    // 三轮预设的后轮向右滚动，标号避开箭头。
    const ly=Math.sign(lx)*Math.cos(p.angle_rad)>.84
      ? (Math.sin(p.angle_rad)>0?25:-25) : (y+oy<-.01?-7:7);
    const title=esc("轮 "+(i+1)+(c.wheels[i].axis?" · "+c.wheels[i].axis:"")+
      "  ("+Number(p.x_mm.toFixed(3))+", "+Number(p.y_mm.toFixed(3))+") mm");
    supports.push(`<g transform="rotate(${angle})">
      <rect x="0" y="-11" width="${len}" height="22" rx="4" fill="#c7d6ee" stroke="#7187aa"/>
      <path d="M16-8H${len}M16 8H${len}" stroke="#f6faff" stroke-width="1.5"/>
      <rect x="${len*.5}" y="-4" width="${len*.29}" height="8" rx="3" fill="#90a9ce"/>
      <path d="M0 0H${len}" stroke="#416bb1" stroke-width="1" stroke-dasharray="3 3"/>
      ${bolts(len-17,-6)}${bolts(len-17,6)}
      </g>`);
    const tread=Array.from({length:7},(_,j)=>`<rect x="${j*8-3.2}" y="-12" width="6.4" height="24" rx="2.8" fill="url(#${id}Rubber)"/>`).join("");
    wheels.push(`<g transform="translate(${x} ${y})" class="draw-wheel" data-position="${i}">
      <title>${title}</title>
      <path d="M0 0L${lx} ${ly}" stroke="#88a0c9" stroke-dasharray="3 2"/>
      <g transform="rotate(${a})">
       <g transform="scale(${size})">
        <rect x="-30" y="-14" width="60" height="28" rx="7" fill="#12243c" stroke="#172946" stroke-width="1.5"/>
        <g clip-path="url(#${id}Tire)">
         <g transform="skewX(${roller}) translate(-24 0)">${tread}</g>
         <path d="M-30 -2H30M-30 2H30" stroke="#111e32" stroke-width="2.1"/>
         <path d="M-30 0H30" stroke="#70a2ea" stroke-width="2.5"/>
        </g>
        <rect x="-29" y="-13" width="58" height="26" rx="6" stroke="#4f637f" fill="none"/>
       </g>
       <path d="M${size*30+4} 0h18m-5-5 5 5-5 5" stroke="#2665ec" stroke-width="2.3" fill="none"/>
      </g>
      <circle cx="${lx}" cy="${ly}" r="10.5" fill="white" stroke="#4b78d7" stroke-width="1.3"/>
      <text x="${lx}" y="${ly+4}" text-anchor="middle" fill="#2056c8" font-size="12" font-weight="700">${i+1}</text>
     </g>`);
  });
  const construction=c.layout==="mecanum4"?
    `<rect x="${-sx*zoom/2}" y="${-sy*zoom/2}" width="${sx*zoom}" height="${sy*zoom}"/>`:
    c.layout==="custom"?"":`<circle r="${c.wheel_distance_mm*zoom}"/>`;
  return `<svg aria-label="底盘俯视图" role="img" viewBox="-174 -144 348 288" font-family="Arial, sans-serif">
    <defs>
     <linearGradient id="${id}Rubber" x2="0" y2="1">
      <stop stop-color="#293d5b"/><stop offset=".2" stop-color="#627896"/><stop offset=".45" stop-color="#263952"/>
      <stop offset=".75" stop-color="#384e6b"/><stop offset="1" stop-color="#192b45"/>
     </linearGradient>
     <linearGradient id="${id}Metal" x2="0.45" y2="1">
      <stop stop-color="#f4f8ff"/><stop offset="1" stop-color="#c2d4f4"/>
     </linearGradient>
     <clipPath id="${id}Tire"><rect x="-28" y="-12" width="56" height="24" rx="6"/></clipPath>
    </defs>
    <g transform="translate(${ox} ${oy})">
     <g stroke="#7a9bd3" stroke-dasharray="5 4" fill="#4382ff" fill-opacity=".035">${construction}
      <path d="M-300 0H300M0-280V280" opacity=".5"/></g>
     <g class="assembly">
      ${supports.join("")}
      <path d="M-34-50H34L50-34V34L34 50H-34L-50 34V-34Z" stroke="#6b87b1" fill="url(#${id}Metal)" stroke-width="1.4"/>
      <path d="M-31-46H31L46-31V31L31 46H-31L-46 31V-31Z" stroke="#fff" fill="none"/>
      ${[0,90,180,270].map(a=>`<g transform="rotate(${a})">${bolts(-33,-33)}
       <rect x="-13" y="-41" width="26" height="4" rx="2" fill="#97aed2" stroke="#7c94b9"/>
       <path d="M-12-36H12" stroke="white"/></g>`).join("")}
      <circle r="31" fill="#f6faff" stroke="#829dc9"/>
      <circle r="26" fill="#edf4ff" stroke="#b1c8eb" stroke-dasharray="2 3"/>
     </g>
     <g fill="none" stroke-width="2.2">
      <path d="M0 0V-64m-4 5 4-5 4 5" stroke="#049477"/>
      <path d="M0 0H64m-5-4 5 4-5 4" stroke="#df5757"/>
     </g>
     <circle r="3.6" fill="#354c70" stroke="white" stroke-width="1.3"/>
     <g font-weight="bold" font-size="11"><text x="-4" y="-70" fill="#008267">Y</text>
     <text x="69" y="4" fill="#cf4a50">X</text></g>
     ${wheels.join("")}
    </g></svg>`;
}

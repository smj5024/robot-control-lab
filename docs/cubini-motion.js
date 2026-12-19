/* Cubini 运动学短片。一个场景单位为机身边长 80 mm，时间为演示秒。
 * 轨迹、碰撞轮廓和接触点独立于帧率，支持任意时刻回放。非实机动力学测量。
 */
(function (world) {
  "use strict";
  const {sin, cos, max, min, abs, exp, hypot, PI} = Math;
  const R = .42, Z = .855, D = 12, HZ = 120;
  const clamp = (a, l=0, h=1) => max(l, min(h, a));
  const blend = (a,b,t) => a+(b-a)*t;
  function fade(a,b,t) {
    const f = clamp((t-a)/(b-a));
    return f*f*(3-2*f);
  }
  const bell = (x,s) => exp(-(x*x)/(s*s));
  const root = z => -3.75+.12*sin(3*z);

  function height(mode,x,z) {
    if (mode===1) return 0;
    if (mode===2) {
      // 两个起降点位于不同的岸台。中间的低地没入河面。
      const edge = abs(x)-.55*sin(z*.7)-.13*cos(z*2.5);
      const bank = fade(2.5,5,edge);
      const outer = fade(2.3,9,abs(z));
      const noise = sin(x*1.3+z*.3)*.13+sin(z*2.1+x*3)*.05+sin(5*x-3*z)*.04;
      return -4.3+(4.3-outer*3.5+noise*max(outer,1-fade(0,2,abs(abs(x)-4))))*bank;
    }
    const side=fade(1.1,3.9,abs(z));
    const earth=.085*sin(2.5*x+z)+.048*sin(5*x-2*z)+.024*cos(8*x+5*z);
    const ridge=.33*bell(x-root(z),.48);
    const stone=(.34+.085*sin(3*z))*bell(x-2.89+.06*sin(z*4),.24)*bell(z,1.8);
    return earth*(1-.8*bell(x-2.25,1.5))+ridge+stone+
      side*(.38+.24*sin(x*.85+z)+.12*cos(3*z+x));
  }

  // 与渲染网格共用分割线。按三角面内插，避免接触点落入凸起地表。
  function surface(mode,x,z) {
    if (mode===1) return 0;
    const i=Math.floor(x*10), j=Math.floor(z*10);
    let u=x*10-i, v=z*10-j;
    const flip = u+v>1;
    const a = (flip?i+1:i)/10, b=(flip?j+1:j)/10, d=flip?-.1:.1;
    if (flip) {u=1-u;v=1-v;}
    return (1-u-v)*height(mode,a,b)+u*height(mode,a+d,b)+v*height(mode,a,b+d);
  }

  const halfTread=.118;
  const strips=new Map();
  // 胎面在每个横截面上是圆弧。固定 x 时，横向最高点只可能在
  // 胎边、网格横线或对角线上。缓存两条轮迹所覆盖的这些线段。
  function treadStrip(i,z) {
    const key=2*i+(z>0?1:0);
    if(strips.has(key))return strips.get(key);
    const segments=[],left=z-halfTread,right=z+halfTread;
    const a=i/10,b=(i+1)/10;
    function add(x0,z0,x1,z1) {
      if(x1-x0<1e-9)return;
      const h=surface(0,x0,z0);
      const slope=(surface(0,x1,z1)-h)/(x1-x0);
      const offset=R*slope/hypot(1,slope);
      segments.push({x0,x1,z0,h,slope,offset,dz:(z1-z0)/(x1-x0)});
    }
    for(const edge of [left,right]){
      const cut=(i+1+Math.floor(10*edge))/10-edge;
      add(a,edge,cut,edge);
      add(cut,edge,b,edge);
    }
    for(let j=Math.ceil(left*10);j<=right*10;j++)add(a,j/10,b,j/10);
    for(let j=Math.floor(left*10);j<=Math.floor(right*10);j++){
      const diag=(i+j+1)/10;
      const x0=max(a,diag-right),x1=min(b,diag-left);
      add(x0,diag-x0,x1,diag-x1);
    }
    strips.set(key,segments);
    return segments;
  }

  function support(x,z) {
    let y=-Infinity,touch=x,touchZ=z;
    for(let i=Math.floor((x-R)*10);i<=Math.floor((x+R)*10);i++){
      for(const line of treadStrip(i,z)){
        if(line.x1<=x-R || line.x0>=x+R)continue;
        const px=clamp(x+line.offset,line.x0,line.x1);
        const arc=Math.sqrt(max(0,R*R-(px-x)**2));
        const top=line.h+line.slope*(px-line.x0)+arc;
        if(top>y){
          y=top;
          touch=px;
          touchZ=line.z0+line.dz*(px-line.x0);
        }
      }
    }
    return {y,touch,touchZ};
  }
  function path(t) {
    if(t<5.45) return -11+2.36*t;
    if(t<6) return 1.862+2.36*(t-5.45)-2.36*(t-5.45)**2/1.1;
    return 2.511-.47*fade(6.45,7.42,t)+.32*fade(7.4,8.1,t)+
      8.9*fade(8.05,12.8,t);
  }
  let track;
  function buildTrack() {
    // 两侧悬架各自积分。以 120 Hz 固定步长求解弹簧和阻尼，跳转时复用相同轨迹。
    const series=[];
    const springs=[{},{}];
    let lastX;
    for(let k=-120;k<=HZ*D;k++){
      const t=k/HZ, x=path(t);
      const wheels=springs.map((s,i)=>{
        const {y,touch,touchZ}=support(x,i?Z:-Z);
        // 只在离开树根后进入抛物段，落地由地形截断。慢镜头使用演示时间。
        const dt=t-3.06;
        if(k===Math.round(3.06*HZ))s.launch=y;
        const air=dt<0 || s.launch===undefined ? 0 :
          max(0,s.launch+2.85*dt-3.85*dt*dt-y);
        const axle=y+air;
        if(lastX===undefined)Object.assign(s,{h:axle,v:0,y,spin:0});
        const dx=x-(lastX??x);
        const speed=air>0 ? 2.36/HZ : Math.sign(dx)*hypot(dx,y-s.y);
        s.spin-=speed/R;
        s.y=y;
        const force=220*(axle-s.h)-20*s.v;
        s.v+=force/HZ;
        s.h+=s.v/HZ;
        const sprung=clamp(s.h,axle-.2,axle+.105);
        return {y:axle,hub:sprung,spin:s.spin,touch,touchZ,air};
      });
      if(k>=0)series.push(wheels);
      lastX=x;
    }
    return series;
  }
  // 机壳和屏幕的下轮廓按直线段处理。每一段覆盖一条水平带，
  // 三角形地面与线性底面之间的最大高差只会出现在网格顶点或裁剪边的交点。
  function bodyFloor(cx,pitch,roll) {
    const s=sin(pitch), c=cos(pitch);
    const spread=abs(cos(roll))+abs(sin(roll));
    let floor=-Infinity;
    function edge(u0,v0,u1,v1,width) {
      const x0=cx+u0*c-v0*s, y0=u0*s+v0*c;
      const x1=cx+u1*c-v1*s, y1=u1*s+v1*c;
      const lo=min(x0,x1), hi=max(x0,x1);
      function at(x,z) {
        const y=hi-lo<1e-9?min(y0,y1):blend(y0,y1,(x-x0)/(x1-x0));
        floor=max(floor,surface(0,x,z)-y);
      }
      // 边框、横竖格线及每格的 x+z 常数对角线。
      for(const x of [lo,hi]){
        at(x,-width);at(x,width);
        for(let i=Math.ceil(-width*10);i<=width*10;i++)at(x,i/10);
        for(let i=Math.ceil((x-width)*10);i<=(x+width)*10;i++)at(x,i/10-x);
      }
      for(let i=Math.ceil(lo*10);i<=hi*10;i++){
        at(i/10,-width);at(i/10,width);
        for(let j=Math.ceil(-width*10);j<=width*10;j++)at(i/10,j/10);
      }
      for(const z of [-width,width]){
        for(let i=Math.ceil((lo+z)*10);i<=(hi+z)*10;i++)at(i/10-z,z);
      }
    }
    // 横滚时取包住实际截面的矩形，给切角和镜头凸缘留出余量。
    const base=.503*spread, face=.42*spread;
    edge(-.49,-base,.49,-base,base);
    if(s<0){
      edge(.49,-base,.49,base,base);
      edge(.49,-face,.594,-face,face);
      edge(.594,-face,.594,face,face);
      edge(.61,.24-.05*abs(sin(roll)),.61,.34+.05*abs(sin(roll)),.06+.34*abs(sin(roll)));
    }
    return floor+.002;
  }

  function offroad(t) {
    if(!track)track=buildTrack();
    const x=path(t), k=min(Math.floor(t*HZ),track.length-2);
    const wheels=track[k].map((entry,i)=>{
      const obj={x,z:i?Z:-Z};
      for(const key in entry)obj[key]=blend(entry[key],track[k+1][i][key],t*HZ-k);
      return obj;
    });
    const fall=fade(5.82,6.55,t)-fade(7.02,7.93,t);
    const hop=fade(2.95,3.21,t)-fade(3.29,3.84,t);
    const kick=.21*bell(t-7.96,.135)-.1*bell(t-8.22,.16);
    const pitch=-.085+.045*sin(5*t)+.24*hop-1.39*fall+kick+.16*bell(t-3.9,.16);
    const roll=-Math.atan2(wheels[1].hub-wheels[0].hub,2*Z)*(1-fall);
    const cx=x+.14+.49*fall-.16*bell(t-7.33,.265);
    const floor=bodyFloor(cx,pitch,roll);
    const high=(wheels[0].hub+wheels[1].hub)*.5+.676;
    const y=max(floor,high-.59*fall+.075*bell(t-7.85,.15));
    return {x:cx,y,z:0,pitch,roll,wheels,fall,
      compression:clamp((.8-(y-(wheels[0].y+wheels[1].y)/2))/.36),
      speed:(path(t+.002)-path(t-.002))/.004};
  }
  // 对平滑启动曲线积分。直接由播放时刻求角度，拖动进度条时也能正确停机。
  function integratedRamp(t,a,b) {
    const f=clamp((t-a)/(b-a));
    return (b-a)*f*f*f*(1-.5*f)+max(0,t-b);
  }
  function assembly(t) {
    const span=1-fade(1.55,2.95,t);
    const screen=1-fade(1.1,2.35,t);
    const shift=fade(7.47,9.15,t)*1.70;
    const y=1.09+.17*span-.025*bell(t-3,.1);
    const cores=[0,1,2].map(i=>{
      const latch=i===1?fade(4.35,5.83,t):fade(5.23,7.05,t);
      const x=shift-i*1.038-(i?(1-latch)*(4.55+i*1.35):0);
      const gap=i?0:span;
      return {x,y:i?1.09:y,z:0,pitch:0,roll:0,screen:i?0:screen,
        span:gap,attach:i?latch:1-span,wheels:[-1,1].map(side=>({
          x:x-.14,y:R+.16*gap,z:side*(Z+gap*.56),spin:-x/R,air:gap*.16
        }))};
    });
    return {cores,wing:1-fade(9,10.86,t),camera:1-fade(3.04,4.17,t),
      // 从工作台远侧横移到轴线上，再下降。俯视时也能连续追踪。
      cameraSlide:1-fade(1.72,3.04,t),wingSlide:1-fade(7.38,9,t),
      rpm:fade(10.94,12,t),phase:51*integratedRamp(t,10.94,12)};
  }
  function flight(t) {
    const cruise=fade(3.65,10.44,t);
    const up=fade(1.03,2.94,t)-fade(9.15,11.33,t);
    const fold=fade(1.57,2.83,t)-fade(8.66,10.55,t);
    const thrust=fade(.06,1.2,t)-fade(11.28,12,t);
    const phase=51*(integratedRamp(t,.06,1.2)-integratedRamp(t,11.28,12));
    const wind=bell(t-3.48,.29)-.55*bell(t-4.03,.34)+.21*bell(t-4.55,.37);
    const x=-6.92+13.84*cruise;
    const z=.42*wind+.48*sin(cruise*PI*2);
    const y=1.096+(3.32+.11*sin(t*3)-.32*wind)*up-.046*bell(t-11.33,.12);
    const pitch=(.025*sin(t*4)-.22*bell(t-4.8,1.1)+.18*bell(t-9,1.15))*up;
    const roll=(-.29*wind+.055*sin(t*3))*up;
    const wheels=[-1,1].map(side=>{
      const dx=-.14-.47*fold, dy=-.676+.62*fold;
      // 与机身 ZXY 旋转一致，收轮时保持轮轴相对机身的对称位置。
      const h=dy*cos(roll)-side*Z*sin(roll);
      const wx=x+dx*cos(pitch)-h*sin(pitch);
      const wz=z+dy*sin(roll)+side*Z*cos(roll);
      const ground=surface(2,wx,wz);
      const wy=max(ground+R,y+dx*sin(pitch)+h*cos(pitch));
      return {x:wx,y:wy,z:wz,air:max(0,wy-ground-R),spin:-up*2};
    });
    return {x,y,z,wheels,pitch,roll,up,thrust,wind,fold,phase};
  }
  function sample(mode,t) {
    if (![0,1,2].includes(mode) || !Number.isFinite(t))throw Error("无效的演示时间或场景");
    return [offroad,assembly,flight][mode](clamp(t,0,D));
  }
  world.CubiniMotion={R,Z,D,water:-3,fade,clamp,blend,bell,height,surface,sample,root};
})(globalThis);

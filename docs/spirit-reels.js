/* 官网、缩略图和逐帧导出共享一个 WebGL 透视场景。2D 画布仅负责成片字幕和合成。 */
(function(T,M){
  "use strict";
  const {PI,sin,cos,max,min,abs}=Math;
  const {clamp,fade,blend}=M;
  const REELS=[
    {
      id:"offroad",title:"林道越野",heroHeading:"小小轮足，翻过林间起伏",
      heroCaption:"看 Cubini 跨过树根，落地时左右弹簧分别压缩。撞上凸石后，轮腿撑住地面，把机身重新抬起。",
      metricLabels:["机身俯仰","车轮状态","行进速度"],
      acts:[
        [0,"草径行进","轮足随地形起伏","左右车轮各自接地，弹簧随路面高差伸缩。"],
        [2.68,"树根跃障","跨越树根","冲上树根后短暂离地，落地时悬架吸收冲击。"],
        [5.55,"撑地自起","轮腿支撑","前倾触地后，轮轴后移，再由连杆撑起机身。"],
        [8.2,"恢复行进","重返林道","恢复直立，越过凸石，继续沿林道行进。"]
      ]
    },{
      id:"assembly",title:"磁吸组装",heroHeading:"一个核心，三种组合",
      heroCaption:"从切角核心到双轮足，再到六轮列车。绕着装配台转一圈，看看屏幕、轮足、云台和飞翼怎样对接。",
      metricLabels:["已连接核心","已接入车轮","顶面模块"],
      acts:[
        [0,"分解视图","核心与接口","前屏与轮足分列三面，金色触点围绕磁吸环排列。"],
        [1.95,"轮足装配","沿轴对接","屏幕与两侧轮足依次贴合，顶面加装云台。"],
        [4.9,"六轮合体","三核串联","两枚动力核心从后方依次对接，组成六轮底盘。"],
        [9,"换装飞翼","双涵道入位","飞翼沿中间核心的法线落锁，两个旋翼反向预转。"]
      ]
    },{
      id:"hovercam",title:"峡谷航拍",heroHeading:"从草地起飞，飞向峡谷",
      heroCaption:"双涵道启动，轮足腾空收起。看 Cubini 在侧风中调整姿态，越过河谷，再伸展悬架落到对岸。",
      metricLabels:["离地间隙","横滚角","轮足"],
      acts:[
        [0,"草地升空","离地收轮","下洗气流吹动草叶，轮腿在离地后向后收起。"],
        [2.96,"阵风稳姿","侧风修正","横向偏移后调整横滚，逐渐恢复悬停姿态。"],
        [5.25,"跨越河谷","峡谷巡航","机身前倾穿越河谷，右下角显示同一场景的前视镜头。"],
        [9.12,"展开着陆","对岸着陆","先伸出两侧轮足，再降低高度，由车轮接地缓冲。"]
      ]
    }
  ];
  REELS.forEach((r,i)=>{
    r.fileName="cubini-"+r.id+".webm";
    r.acts=r.acts.map(([jump,name,badge,subtitle],k)=>({jump,label:(k+1)+" · "+name,badge,subtitle}));
    r.code="0"+(i+1);
  });

  // 生成高动态范围的摄影棚柔光箱。它只为曲面提供反射和漫反射照明。
  function softboxes(renderer){
    const w=256,h=128,buf=new Float32Array(4*w*h);
    for(let y=0;y<h;y++)for(let x=0;x<w;x++){
      const u=x/w,v=y/h,k=(y*w+x)*4;
      const strip=(x0,y0,a,b)=>Math.exp(-(((u-x0)/a)**8+((v-y0)/b)**8));
      const warm=strip(.07,.69,.048,.17)*4+strip(.57,.64,.11,.082)*4;
      const cool=strip(.82,.64,.029,.21)*7+strip(.35,.54,.028,.18)*4;
      const l=.025+.08*fade(.3,.83,v)+.6*strip(.45,.91,.35,.098);
      buf.set([l+warm+cool*.6,l+warm*.93+cool*.82,l*1.3+warm*.8+cool,1],k);
    }
    const src=new T.DataTexture(buf,w,h,T.RGBAFormat,T.FloatType);
    src.mapping=T.EquirectangularReflectionMapping;src.needsUpdate=true;
    const gen=new T.PMREMGenerator(renderer);
    const env=gen.fromEquirectangular(src);
    src.dispose();gen.dispose();
    return env.texture;
  }

  function stage(mode,env) {
    const scene=new T.Scene(),studio=mode===1;
    scene.background=new T.Color(mode===0?0xb8c0a3:0xf5dccc);
    scene.environment=env;
    const ground=window.CubiniGround(scene,mode);
    const robots=Array.from({length:studio?3:1},(_,i)=>new window.CubiniParts.Robot(i));
    for(const robot of robots)scene.add(robot.group);
    const sun=new T.DirectionalLight(studio?0xf5faff:mode?0xffd39b:0xffebc3,studio?3.2:3.6);
    sun.castShadow=true;
    sun.shadow.mapSize.set(1024,1024);
    const d=studio?6.95:mode?6:3.6;
    Object.assign(sun.shadow.camera,{left:-d,right:d,top:d,bottom:-d,near:.5,far:31});
    sun.shadow.camera.updateProjectionMatrix();
    sun.shadow.bias=-.00021;
    sun.shadow.normalBias=.009;
    const bounce=new T.DirectionalLight(studio?0xddecff:0xfff3db,studio?.9:.61);
    bounce.position.set(3,5,4);
    scene.add(sun,sun.target,bounce,new T.HemisphereLight(0xe4f4ff,studio?0xaabac9:0x867966,1.06));
    return {scene,robots,sun,ground};
  }

  function pose(index,t,data){
    const {x,y,z}=data.cores?.[0]??data;
    if(index===0){
      const fall=fade(5.38,6.25,t)-fade(7.94,8.78,t);
      const hop=fade(2,3.12,t)-fade(3.6,4.6,t);
      return [x,y-.17+.14*fall,z,.71+.375*sin(t*1.09-1.8)+.43*fall,
        .24+.088*cos(t*1.05)+.048*fall,4.99+.77*hop+.23*fall+.34*sin(t)];
    }
    if(index===1){
      const train=fade(3.96,6.3,t),wing=fade(8.3,10.2,t);
      return [x-.99*train+.28*data.cores[0].screen,y-.12+.41*wing,0,
        .68+.34*sin(t*.97)+.115*train,.407+.139*sin(t*.96+.2)+.08*wing,
        6.45-1.78*fade(1.05,3.35,t)+1.88*train+.48*wing];
    }
    const a=fade(3,6.4,t),b=fade(7.8,11.35,t);
    return [x,y+.03,z,.7+.47*a-.58*b+.22*sin(t*1.5),
      .37-.30*data.up+.147*a+.085*sin(t*1.6),5.43+.38*data.up+.36*sin(t*1.54)];
  }
  function cameraFor(camera,view,aspect,orbit,hero,portrait) {
    const [x,y,z,az,el,d]=view;
    const a=az+(orbit?.yaw||0), b=clamp(el+(orbit?.pitch||0),.048,1.49);
    const r=d/(orbit?.zoom||1)*(hero?(portrait?1.07:1.05):1);
    camera.aspect=aspect;camera.clearViewOffset();
    camera.position.set(x+r*cos(a)*cos(b),y+r*sin(b),z+r*sin(a)*cos(b));
    camera.lookAt(x,y,z);
    if(hero&&!portrait)camera.setViewOffset(aspect,1,-.193*aspect,.016,aspect,1);
    camera.updateProjectionMatrix();
  }
  // 正交视图保持物体尺寸和投影平行，不受与镜头距离的影响。俯视时 +X 朝右。
  function drawingCamera(cam,view,orbit,aspect,index){
    const [x,y,z]=view;
    const [az,el]={front:[0,0],side:[PI/2,0],top:[PI/2,PI/2],iso:[PI/4,.61548]}[orbit.mode];
    const a=az+orbit.yaw, b=clamp(el+orbit.pitch,0,PI/2-.0001);
    const h=(index===1?1.96:1.52)/orbit.zoom;
    Object.assign(cam,{left:-h*aspect,right:h*aspect,top:h,bottom:-h});
    cam.position.set(x+4.5*cos(a)*cos(b),y+4.5*sin(b),z+4.5*sin(a)*cos(b));
    cam.lookAt(x,y,z);
    cam.updateProjectionMatrix();
  }
  function scaleBar(ctx,w,h,cam) {
    const px=h*.5/(cam.top-cam.bottom);
    ctx.save();ctx.translate(w*.026,h*.787);
    ctx.fillStyle="rgba(5,16,30,.79)";
    ctx.fillRect(-8,-h*.047,px+16,h*.073);
    ctx.strokeStyle="#b7efff";ctx.lineWidth=2;
    ctx.beginPath();ctx.moveTo(0,-4);ctx.lineTo(0,5);ctx.lineTo(px,5);ctx.lineTo(px,-4);ctx.stroke();
    ctx.fillStyle="#fff";ctx.font="bold "+Math.round(h*.021)+"px Consolas,monospace";
    ctx.fillText("40 mm",0,-h*.014);
    ctx.restore();
  }
  function stats(index,f) {
    const angle=a=>(a*180/PI).toFixed(1)+"°";
    if(index===0)return [angle(f.pitch),f.wheels.some(w=>w.air>.008)?"腾空":"接地",
      (f.speed*.08).toFixed(2)+" m/s"];
    if(index===1){
      const n=f.cores.filter(c=>c.attach>=1).length;
      return [n+" / 3",n*2+" / 6",f.wing===0?"云台 + 飞翼":f.camera===0?"云台":"待装"];
    }
    const gap=min(...f.wheels.map(w=>min(w.air,w.y-M.R-M.water)));
    return [Math.round(gap*80)+" mm",angle(f.roll),
      f.fold===0?"展开":f.fold>.99?"收起":"收放中"];
  }

  function caption(ctx,w,h,reel,act) {
    ctx.save();ctx.scale(w/1280,h/720);
    const dim=ctx.createLinearGradient(0,570,0,720);
    dim.addColorStop(0,"rgba(1,10,18,0)");dim.addColorStop(1,"rgba(1,10,18,.82)");
    ctx.fillStyle=dim;ctx.fillRect(0,570,1280,150);
    ctx.fillStyle="#061527c9";ctx.beginPath();ctx.roundRect(26,24,214,43,9);ctx.fill();
    ctx.fillStyle="#86eaff";ctx.font="bold 17px Consolas, monospace";ctx.fillText(reel.code,42,51);
    ctx.fillStyle="#ffffff";ctx.font="600 18px Microsoft YaHei, sans-serif";ctx.fillText(act.badge,83,52);
    ctx.font="22px Microsoft YaHei, sans-serif";ctx.fillText(act.subtitle,39,675);
    ctx.restore();
  }
  class CubiniRigEngine {
    constructor() {
      if(!T)return;
      const canvas=document.createElement("canvas");
      const context=canvas.getContext("webgl2",{antialias:true,alpha:false,powerPreference:"high-performance"});
      if(!context)return;
      const renderer=this.renderer=new T.WebGLRenderer({canvas,context,antialias:true});
      renderer.shadowMap.enabled=true;
      renderer.shadowMap.type=T.PCFSoftShadowMap;
      renderer.toneMapping=T.ACESFilmicToneMapping;
      renderer.toneMappingExposure=.95;
      this.env=softboxes(renderer);
      this.lens=new window.CubiniLens(renderer);
      this.camera=new T.PerspectiveCamera(35,16/9,.035,240);
      this.drawing=new T.OrthographicCamera(-2,2,2,-2,.015,220);
      this.forward=new T.PerspectiveCamera(62,16/9,.035,240);
      this.scenes=[];
    }

    renderToCanvas(ctx,w,h,index,t,options={}) {
      const reel=REELS[index], raw=M.sample(index,t);
      const actIdx=reel.acts.filter(act=>act.jump<=t).length-1;
      const info={actIdx,metrics:stats(index,raw)};
      const gl=this.renderer;
      if(!gl)return info;
      const {isHero=false,clean=false,orbit,portrait=false}=options;
      const {scene,robots,sun,ground}=this.scenes[index]??=stage(index,this.env);
      const frames=raw.cores||[raw];
      robots.forEach((bot,i)=>bot.set(frames[i],t,index,raw));
      ground(frames,t);
      const view=pose(index,t,raw);
      sun.target.position.set(view[0],view[1],view[2]);
      sun.position.copy(sun.target.position).add(new T.Vector3(index===1?-2:-4,7,index===1?3:-3));
      const ortho=orbit?.mode && orbit.mode!=="follow";
      const camera=ortho?this.drawing:this.camera;
      if(ortho)drawingCamera(camera,view,orbit,w/h,index);
      else cameraFor(camera,view,w/h,orbit,isHero,portrait);
      const canvas=gl.domElement;
      if(canvas.width!==w||canvas.height!==h)gl.setSize(w,h,false);
      this.lens.render(scene,camera,w,h,index,ortho?4.5:view[5]/(orbit?.zoom||1));
      ctx.drawImage(canvas,0,0,w,h);
      // 机载画中画从机头的独立相机拍摄，不裁切主画面。
      if(!isHero&&!clean&&!ortho&&index===2&&t>=5.25&&t<9.12){
        const cam=this.forward;
        const body=robots[0].body;
        cam.position.set(.634,.292,0).applyQuaternion(body.quaternion).add(body.position);
        cam.lookAt(raw.x+5,raw.y-2.4,raw.z);
        const pw=Math.round(w*.223),ph=Math.round(h*.223);
        gl.setViewport(0,0,pw,ph);
        gl.setScissor(0,0,pw,ph);gl.setScissorTest(true);
        gl.render(scene,cam);
        gl.setScissorTest(false);gl.setViewport(0,0,w,h);
        ctx.drawImage(canvas,0,h-ph,pw,ph,w*.755,h*.6,pw,ph);
        ctx.strokeStyle="#e2f9ff";ctx.lineWidth=w/900;
        ctx.strokeRect(w*.755,h*.6,pw,ph);
      }
      if(ortho&&!clean)scaleBar(ctx,w,h,camera);
      if(!isHero&&!clean)caption(ctx,w,h,reel,reel.acts[actIdx]);
      return info;
    }
  }
  function pickVideoMime() {
    if(!window.MediaRecorder)return "";
    return ["video/webm;codecs=vp9","video/webm;codecs=vp8","video/webm"].find(m=>MediaRecorder.isTypeSupported(m))||"";
  }
  window.SpiritReels={DURATION:12,REELS,CubiniRigEngine,pickVideoMime};
})(window.THREE,window.CubiniMotion);

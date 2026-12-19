/* Cubini 机械组件。+X 为前屏，+Y 向上，轮轴沿 Z，尺寸按 80 mm 机身归一化。 */
(function(T, M) {
  "use strict";
  if (!T) return;
  const {cos, sin, PI, abs, max, min} = Math;
  const V=T.Vector3, TAU=2*PI;
  const paint=(metalness,roughness)=>new T.MeshStandardMaterial({
    metalness,roughness,vertexColors:true,envMapIntensity:1.18
  });
  const alloy=paint(.67,.265), enamel=paint(.32,.29), rubber=paint(.05,.71);
  const glass=paint(.55,.145), graphite=paint(.48,.375);
  const led=new T.MeshBasicMaterial({vertexColors:true,toneMapped:false});
  const silver=0xd9e4ed, pearl=0xe7e9e4, slate=0x384a5b, ink=0x101a26;
  const copper=0xff7c30, cyan=0x5effff, brass=0xffbf54;
  const local=new T.Matrix4(), normal=new T.Matrix3(), tmp=new V(), shade=new T.Color();
  // 按材质合并每个刚体的静止零件，螺钉、触点、胎块不各自占一次绘制调用。
  class Part {
    constructor(){this.buffers=new Map();}
    add(geo,mat,col,x=0,y=0,z=0,rx=0,ry=0,rz=0) {
      let a=this.buffers.get(mat);
      if(!a){a={p:[],n:[],c:[],idx:[]};this.buffers.set(mat,a);}
      local.makeRotationFromEuler(new T.Euler(rx,ry,rz));
      local.setPosition(x,y,z);
      normal.getNormalMatrix(local);
      const {position:p,normal:n}=geo.attributes, base=a.p.length/3;
      shade.set(col);
      for(let i=0;i<p.count;i++){
        tmp.fromBufferAttribute(p,i).applyMatrix4(local);a.p.push(tmp.x,tmp.y,tmp.z);
        tmp.fromBufferAttribute(n,i).applyMatrix3(normal);a.n.push(tmp.x,tmp.y,tmp.z);
        a.c.push(shade.r,shade.g,shade.b);
      }
      if(geo.index)for(const i of geo.index.array)a.idx.push(base+i);
      else for(let i=0;i<p.count;i++)a.idx.push(base+i);
    }
    build() {
      const group=new T.Group();
      for(const [mat,a] of this.buffers){
        const geo=new T.BufferGeometry();
        for(const [key,values] of [["position",a.p],["normal",a.n],["color",a.c]])
          geo.setAttribute(key,new T.Float32BufferAttribute(values,3));
        geo.setIndex(a.idx);
        const mesh=new T.Mesh(geo,mat);
        mesh.castShadow=mat!==led;
        mesh.receiveShadow=mat!==led;
        group.add(mesh);
      }
      return group;
    }
    box(m,c,x,y,z,a,b,d,rx=0,ry=0,rz=0){
      this.add(new T.BoxGeometry(a,b,d),m,c,x,y,z,rx,ry,rz);
    }
    axle(m,c,x,y,z,r,d,sides=32){
      this.add(new T.CylinderGeometry(r,r,d,sides),m,c,x,y,z,PI/2);
    }
    ring(m,c,x,y,z,r,w,segments=40){
      this.add(new T.TorusGeometry(r,w,6,segments),m,c,x,y,z);
    }
    // 层叠八边形轮廓沿 Z 轴车出倒角，面与面分开计算法线。
    bevel(m,c,h,cut,z0,z1,edge) {
      const pts=[];
      function rim(r,z){
        const a=r-cut;
        return [[r,a,z],[a,r,z],[-a,r,z],[-r,a,z],[-r,-a,z],[-a,-r,z],[a,-r,z],[r,-a,z]];
      }
      const bands=[rim(h-edge,z0),rim(h,z0+edge),rim(h,z1-edge),rim(h-edge,z1)];
      for(let i=0;i<8;i++){
        const j=(i+1)%8;
        for(let k=0;k<3;k++){
          const l=bands[k],p=bands[k+1];
          pts.push(...l[i],...l[j],...p[j],...l[i],...p[j],...p[i]);
        }
        pts.push(0,0,z0,...bands[0][j],...bands[0][i],0,0,z1,...bands[3][i],...bands[3][j]);
      }
      const geo=new T.BufferGeometry();
      geo.setAttribute("position",new T.Float32BufferAttribute(pts,3));
      geo.computeVertexNormals();
      this.add(geo,m,c);
    }
  }
  function circle(n,fn){
    for(let i=0;i<n;i++){const a=i*TAU/n;fn(cos(a),sin(a),a,i);}
  }
  function stamp(b,z) {
    // 环形接口上的凹刻字样用细实体构成，转到背面或俯视时仍与机身共面。
    const rows=["11101010110010100101","10001010101010110101","10001010110010111101","10001010101010101101","11101110110010100101"];
    rows.forEach((row,j)=>[...row].forEach((bit,i)=>{
      if(bit==="1")b.box(graphite,slate,(i-9.5)*.013,(2-j)*.014,z,.014,.015,.001);
    }));
  }
  function blank() {
    const b=new Part();
    b.bevel(alloy,0xb5c3d0,.492,.094,-.492,.492,.084);
    return b.build();
  }
  function plate() {
    const b=new Part();
    b.bevel(graphite,0x475462,.398,.086,.487,.496,.003);
    b.bevel(enamel,pearl,.392,.085,.495,.503,.003);
    b.axle(graphite,slate,0,0,.504,.299,.004,52);
    b.axle(alloy,silver,0,0,.506,.285,.005,52);
    b.axle(graphite,slate,0,0,.509,.213,.004,48);
    b.axle(enamel,0xe0e5e7,0,0,.511,.197,.003,48);
    stamp(b,.513);
    b.ring(alloy,0xf7f9fa,0,0,.51,.291,.0045);
    circle(12,(c,s,a,i)=>{
      b.axle(graphite,ink,c*.253,s*.253,.51,.017,.004,10);
      b.axle(i%3?alloy:graphite,i%3?brass:0x8697ac,c*.253,s*.253,.514,.012,.006,8);
    });
    for(const x of [-1,1]) for(const y of [-1,1]){
      b.axle(alloy,slate,x*.331,y*.331,.503,.016,.005,12);
      b.axle(graphite,ink,x*.331,y*.331,.506,.008,.004,6);
    }
    return b.build();
  }
  function screen() {
    const b=new Part();
    b.bevel(alloy,slate,.42,.084,-.025,.024,.014);
    b.bevel(graphite,ink,.407,.079,.022,.036,.006);
    b.bevel(glass,0x091321,.39,.08,.031,.049,.012);
    b.axle(alloy,slate,0,.292,.049,.043,.012);
    b.axle(glass,0x09182d,0,.292,.057,.036,.008);
    b.axle(enamel,0x32649b,0,.292,.062,.019,.005);
    b.axle(led,0xccffff,.006,.30,.065,.006,.002,8);
    for(const x of [-.159,.159]){
      b.axle(graphite,0x172a3f,x,.293,.05,.015,.005,12);
    }
    b.box(led,0xff9954,0,-.32,.053,.092,.009,.004);
    return b.build();
  }
  function expression() {
    const b=new Part();
    for(const x of [-.153,.153]){
      for(let j=-5;j<=5;j++)for(let i=-3;i<=3;i++){
        if((j/5.45)**2+(i/3.75)**2<1)
          b.box(led,abs(j)<4?0x72ffff:0x28c9ff,x+i*.022,j*.023,0,.019,.020,.003);
      }
    }
    return b.build();
  }
  function wheel() {
    const b=new Part();
    const profile=[[.273,-.118],[.317,-.128],[.376,-.109],[.401,-.081],[.401,.081],
      [.376,.109],[.317,.128],[.273,.118],[.273,-.118]].map(p=>new T.Vector2(...p));
    b.add(new T.LatheGeometry(profile,52),rubber,0x11161b,0,0,0,PI/2);
    circle(34,(c,s,a,i)=>{
      for(const sign of [-1,1]){
        const q=a+.027*sign;
        b.box(rubber,i%3?0x1b1f25:0x171b25,.401*cos(q),.401*sin(q),.055*sign,
          .034,.045,.111,.24*sign,0,q);
      }
    });
    for(const side of [-1,1]){
      b.ring(rubber,0x11161e,0,0,.123*side,.311,.006);
      b.ring(alloy,0x8797a9,0,0,.114*side,.271,.012);
      b.ring(graphite,slate,0,0,.092*side,.248,.022);
    }
    b.axle(graphite,0x152130,0,0,-.047,.256,.075);
    b.axle(alloy,0x5b6773,0,0,.002,.211,.01);
    circle(18,(c,s)=>b.axle(graphite,0x121923,c*.185,s*.185,.014,.012,.02,8));
    circle(6,(c,s,a,i)=>{
      b.box(alloy,slate,.156*c,.156*s,.068,.19,.078,.077,0,0,a+.12);
      b.box(alloy,0xa4b1bd,.162*c,.162*s,.108,.16,.042,.011,0,0,a+.12);
      b.axle(alloy,silver,.078*c,.078*s,.127,.014,.012,8);
      if(!i)b.box(enamel,copper,.296,0,.13,.033,.05,.005);
    });
    b.axle(graphite,ink,0,0,.063,.104,.129);
    b.ring(alloy,copper,0,0,.13,.056,.011,24);
    b.axle(alloy,slate,0,0,.133,.044,.018,6);
    return b.build();
  }
  function shoulder() {
    const b=new Part();
    b.axle(graphite,slate,0,0,0,.228,.094);
    b.axle(alloy,silver,0,0,.045,.202,.076);
    b.ring(alloy,0xa4bbc9,0,0,.086,.179,.008);
    b.axle(graphite,ink,0,0,.087,.13,.027);
    b.axle(alloy,0x758899,0,0,.1,.098,.043);
    b.axle(alloy,0x939fa9,.164,-.03,.095,.054,.106,20);
    b.axle(graphite,ink,.164,-.03,.156,.028,.018,6);
    b.axle(graphite,slate,0,0,.127,.057,.012,6);
    circle(6,(c,s)=>b.axle(graphite,ink,c*.16,s*.16,.088,.014,.009,8));
    return b.build();
  }
  // 三级套筒的外管、中套和活塞杆各自定长。局部 +Y 沿肩轴指向轮轴。
  function legSection(which) {
    const b=new Part();
    const rod=(m,c,r,h,y)=>b.add(new T.CylinderGeometry(r,r,h,18),m,c,0,y,0);
    if(which===1){
      rod(alloy,0xb1c2d0,.051,.356,0);
      rod(graphite,slate,.057,.033,.161);
    }else{
      const upper=which===0;
      rod(upper ? graphite : alloy,upper ? slate : silver,upper ? .069 : .037,.362,upper ? .181 : -.181);
      if(upper){
        rod(alloy,0xa2b2c0,.075,.064,.315);
        rod(enamel,copper,.076,.016,.332);
        b.box(alloy,silver,0,.166,.065,.066,.19,.013);
      }else{
        // 下座固定在轮端，偏置销连接避震器，随轮腿摆动。
        b.box(alloy,0xa2b3c2,-.062,-.115,0,.168,.056,.058);
        b.axle(graphite,slate,-.132,-.115,.017,.047,.086,18);
        b.axle(alloy,silver,-.132,-.115,.062,.025,.014,6);
        b.axle(alloy,0x78868f,0,0,.102,.061,.205,20);
      }
      b.axle(alloy,silver,0,0,0,.092,.074,20);
      b.axle(graphite,slate,0,0,.042,.059,.027,18);
      b.axle(alloy,0x8a98aa,0,0,.059,.034,.012,6);
    }
    return b.build();
  }
  function springSeat(sign){
    const b=new Part();
    b.add(new T.CylinderGeometry(.072,.072,.034,18),graphite,ink,0,.045*sign,0);
    b.add(new T.CylinderGeometry(.044,.044,.048,16),alloy,silver,0,.017*sign,0);
    b.add(new T.SphereGeometry(.038,14,8),graphite,slate);
    return b.build();
  }
  function shock(){
    const b=new Part();
    const curve=new T.CatmullRomCurve3(Array.from({length:81},(_,i)=>
      new V(.056*cos(i*PI/5),i/80,.056*sin(i*PI/5))));
    b.add(new T.TubeGeometry(curve,96,.012,6,false),enamel,copper);
    return b.build();
  }
  function camera() {
    const b=new Part();
    b.add(new T.CylinderGeometry(.238,.26,.08,36),graphite,ink,0,.04,0);
    b.add(new T.CylinderGeometry(.226,.233,.021,36),alloy,copper,0,.081,0);
    for(const z of [-.177,.177]){
      b.box(graphite,slate,0,.164,z,.127,.212,.052);
      b.axle(alloy,0x8899a7,0,.25,z,.081,.062);
    }
    b.add(new T.SphereGeometry(.171,24,16),alloy,0x536877,0,.25,0);
    b.add(new T.CylinderGeometry(.125,.125,.132,32),graphite,ink,.139,.25,0,0,0,PI/2);
    b.add(new T.TorusGeometry(.105,.008,6,30),alloy,silver,.204,.25,0,0,PI/2);
    b.add(new T.SphereGeometry(.086,22,12),glass,0x122e57,.174,.25,0);
    return b.build();
  }
  function wing(){
    const b=new Part();
    b.add(new T.CylinderGeometry(.253,.271,.16,36),graphite,ink,0,.08,0);
    b.box(graphite,slate,0,.151,0,.34,.125,1.81);
    b.box(alloy,silver,0,.213,0,.252,.032,1.61);
    b.add(new T.CylinderGeometry(.231,.232,.024,32),alloy,0x71828e,0,.24,0);
    for (const s of [-1,1]){
      const z=s*1.206;
      const prof=[[.515,-.091],[.528,-.135],[.59,-.135],[.633,-.057],[.642,.072],
        [.621,.118],[.549,.118],[.516,.071],[.515,-.091]].map(p=>new T.Vector2(...p));
      b.add(new T.LatheGeometry(prof,56),graphite,0x263649,0,.158,z);
      for(const [r,y,w,c] of [[.599,.277,.012,silver],[.633,.104,.013,copper],
        [.547,.26,.009,0x66869e]]){
        b.add(new T.TorusGeometry(r,w,6,52),alloy,c,0,y,z,PI/2);
      }
      for(let i=0;i<3;i++)b.box(graphite,slate,0,.094,z,1.082,.043,.035,0,PI*i/3);
      b.box(led,s>0?cyan:0xff7946,.62,.18,z,.048,.043,.12);
      b.add(new T.CylinderGeometry(.104,.125,.16,24),alloy,ink,0,.155,z);
    }
    return b.build();
  }
  function rotor(){
    const b=new Part();
    circle(6,(c,s,a)=>b.box(alloy,0x536477,c*.28,0,-s*.28,.42,.019,.1,.19,a,.025));
    b.add(new T.SphereGeometry(.109,16,10),alloy,0x697f92);
    return b.build();
  }
  // 由两个真实销轴中心确定杆轴，沿轮轴投影定向，避免滚转时端点脱开。
  const axisZ=new V(0,0,1), axisY=new V(0,1,0);
  const basis=new T.Matrix4(), q=new T.Quaternion();
  function align(a,b,axle){
    const y=b.clone().sub(a).normalize();
    const x=y.clone().cross(axle).normalize();
    return q.setFromRotationMatrix(basis.makeBasis(x,y,x.clone().cross(y)));
  }
  function pose(node,p,rotation){
    node.position.copy(p);
    node.quaternion.copy(rotation);
  }
  let parts;
  class Robot {
    constructor(kind) {
      if(!parts)parts={case:blank(),plate:plate(),screen:screen(),eyes:expression(),wheel:wheel(),
        shoulder:shoulder(),bar:legSection(0),sleeve:legSection(1),piston:legSection(2),
        top:springSeat(1),bottom:springSeat(-1),shock:shock(),wing:wing(),rotor:rotor(),camera:camera()};
      this.group=new T.Group();
      this.body=parts.case.clone();
      this.group.add(this.body);
      for(const [x,y] of [[0,0],[0,PI],[PI/2,0],[-PI/2,0],[0,-PI/2],[0,PI/2]]){
        const face=parts.plate.clone();
        face.rotation.set(x,y,0);
        this.body.add(face);
      }
      if(kind===0){
        this.screen=parts.screen.clone();
        this.screen.rotation.y=PI/2;
        this.eyes=parts.eyes.clone();
        this.eyes.position.set(0,-.01,.055);
        this.screen.add(this.eyes);
        this.body.add(this.screen);
      }
      this.legs=[-1,1].map(side=>{
        const leg={};
        for(const key of ["shoulder","wheel","bar","sleeve","piston","top","bottom","shock"]){
          leg[key]=parts[key].clone();
          leg[key].scale.z=side;
          this.group.add(leg[key]);
        }
        return leg;
      });
      this.pod=parts.camera.clone();
      this.body.add(this.pod);
      this.wing=parts.wing.clone();
      this.body.add(this.wing);
      this.rotors=[-1,1].map(side=>{
        const r=parts.rotor.clone();r.position.set(0,.209,side*1.206);
        this.wing.add(r);
        return r;
      });
      // 高速旋翼用一帧曝光内的扇叶弧线补运动模糊，转轴依然连续旋转。
      this.sweeps=this.rotors.map(r=>{
        const plane=new T.Group();
        const mat=new T.MeshBasicMaterial({color:0xb6ceeb,transparent:true,opacity:0,
          depthWrite:false,side:T.DoubleSide});
        const arc=new T.RingGeometry(.125,.488,16,1,-.49,.86);
        for(let k=0;k<6;k++){
          const fan=new T.Mesh(arc,mat);
          fan.rotation.set(-PI/2,0,k*PI/3);
          plane.add(fan);
        }
        r.add(plane);
        for(const child of r.children){
          if(child.isMesh){
            child.material=child.material.clone();
            child.material.transparent=true;
          }
        }
        return mat;
      });
      this.kind=kind;
    }
    set(state,t,mode,assembly) {
      const {x,y,z,roll,pitch,fall=0}=state;
      this.body.position.set(x,y,z);
      this.body.rotation.set(roll,0,pitch,"ZXY");
      if(this.screen){
        this.screen.position.x=.542+(state.screen||0)*1.16;
        this.eyes.visible=!state.screen && (mode!==1 || t>2.83);
        const blink=1-.94*M.bell((t+.85)%3.43-1.7,.065);
        this.eyes.scale.y=blink*(1-.91*fall);
      }
      const rig=mode===1;
      this.wing.visible=mode===2 || (rig && this.kind===1);
      if(this.wing.visible){
        const separation=rig?assembly.wing*2.75:0;
        this.wing.position.y=.517+separation;
        this.wing.position.z=rig?-8*(assembly.wingSlide??0):0;
        this.wing.rotation.y=rig?assembly.wing*.61:0;
        const speed=rig?assembly.rpm:state.thrust;
        const phase=rig?assembly.phase:state.phase;
        this.rotors.forEach((r,i)=>{
          r.rotation.y=(i?1:-1)*phase;
          // 曝光期间叶片扫过一小段圆弧，低速时保留原本的轮廓。
          this.sweeps[i].opacity=.21*speed;
          for(const part of r.children){
            if(part.isMesh)part.material.opacity=1-.69*speed;
          }
        });
      }
      this.pod.visible=rig && this.kind===0;
      if(this.pod.visible) {
        this.pod.position.y=.515+assembly.camera*2.9;
        this.pod.position.z=-7*(assembly.cameraSlide??0);
        this.pod.rotation.y=.43*sin(1.7*t);
      }
      this.legs.forEach((leg,i)=>{
        const side=i?1:-1, w=state.wheels[i];
        const shift=(state.span||0)*.56;
        const p=new V(0,0,side*(.564+shift)).applyQuaternion(this.body.quaternion);
        p.add(this.body.position);
        const bodyQ=this.body.quaternion;
        pose(leg.shoulder,p,bodyQ);
        // 越野时轮轴保持水平；飞行时先跟随机身，再叠加轮胎自转。
        leg.wheel.position.set(w.x,w.y,w.z);
        if(mode===2)leg.wheel.quaternion.copy(bodyQ);
        else leg.wheel.quaternion.identity();
        leg.wheel.rotateZ(w.spin);
        const axle=axisZ.clone().applyQuaternion(leg.wheel.quaternion);
        const upper=new V(0,0,.105*side).applyQuaternion(bodyQ).add(p);
        const lower=leg.wheel.position.clone().addScaledVector(axle,-.204*side);
        const armQ=align(upper,lower,axle);
        pose(leg.bar,upper,armQ);
        pose(leg.sleeve,upper.clone().lerp(lower,.5),armQ);
        pose(leg.piston,lower,armQ);
        const top=new V(.164,-.03,.127*side).applyQuaternion(bodyQ).add(p);
        const bottom=new V(-.132,-.115,.017*side).applyQuaternion(armQ).add(lower);
        const shockQ=align(top,bottom,axle);
        pose(leg.top,top,shockQ);
        pose(leg.bottom,bottom,shockQ);
        const direction=axisY.clone().applyQuaternion(shockQ);
        pose(leg.shock,top.clone().addScaledVector(direction,.055),shockQ);
        // 只改变弹簧节距，弹簧座、套筒和活塞均保持原始尺寸。
        leg.shock.scale.y=max(.001,top.distanceTo(bottom)-.11);
      });
    }
  }
  window.CubiniParts={Part,Robot};
})(window.THREE,window.CubiniMotion);

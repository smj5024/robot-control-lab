/* 近景台面、地形和轮下阴影。可见地面与支撑求解共享三角网格。 */
(function(T,M) {
  "use strict";
  if(!T)return;
  const {cos,sin,abs,PI,max,min}=Math;
  const {height,fade,root,clamp,surface}=M;
  function rng(seed) {
    return ()=>((seed=Math.imul(1664525,seed)+1013904223>>>0)/4294967296);
  }
  function grain(mode) {
    const n=512,bytes=new Uint8Array(n*n*4), r=rng(124);
    for(let i=0;i<n*n;i++){
      const a=r(),b=r();
      const tone=mode===1?213+21*a+19*b:79+147*a+26*b;
      bytes.set([tone,tone,tone,255],4*i);
    }
    const tex=new T.DataTexture(bytes,n,n);
    tex.wrapS=tex.wrapT=T.RepeatWrapping;
    tex.generateMipmaps=true;
    tex.magFilter=T.LinearFilter;
    tex.minFilter=T.LinearMipmapLinearFilter;
    tex.needsUpdate=true;
    return tex;
  }
  function terrain(scene,mode) {
    const p=[], uv=[], idx=[], c=[], rand=rng(61);
    const brown=new T.Color(0x866345),green=new T.Color(mode?0x6d7629:0x456232);
    const stone=new T.Color(0x746454),base=new T.Color();
    const zs=[],xs=[];
    for(let i=-200;i<=200;i++)xs.push(i/10);
    for(let j=-110;j<=110;j++)zs.push(j/10);
    const w=xs.length;
    for(const [j,z] of zs.entries())for(const [i,x] of xs.entries()){
      const y=height(mode,x,z);
      p.push(x,y,z);
      uv.push(x*.55,z*.55);
      const variation=.81+.09*sin(5*x-z*4)+.13*cos(3*z+x*1.4)+.13*rand();
      const margin=abs(z)+.16*sin(4*x)+.06*sin(z*8);
      if(mode)base.copy(stone).lerp(green,fade(-1.1,-.05,y));
      else {
        base.copy(brown).lerp(green,fade(1.08,1.98,margin));
        base.lerp(stone,clamp((.42-abs(x-2.89+.06*sin(z*4)))*6)*clamp(2.3-abs(z)));
        base.lerp(new T.Color(0x593a24),clamp((.32-abs(x-root(z)))*9));
      }
      const patches=mode?.93:.8+.37*sin(x*2+z)*cos(z*4)+.28*sin(x+z*3);
      base.multiplyScalar(variation*patches);
      c.push(base.r,base.g,base.b);
      if(i<w-1&&j<zs.length-1) {
        const k=i+j*w;
        idx.push(k,k+w,k+1,k+1,k+w,k+w+1);
      }
    }
    const g=new T.BufferGeometry();
    g.setAttribute("position",new T.Float32BufferAttribute(p,3));
    g.setAttribute("uv",new T.Float32BufferAttribute(uv,2));
    g.setAttribute("color",new T.Float32BufferAttribute(c,3));
    g.setIndex(idx);g.computeVertexNormals();
    const tex=grain(mode);
    const mat=new T.MeshStandardMaterial({map:tex,bumpMap:tex,bumpScale:.026,vertexColors:true,roughness:.92});
    const mesh=new T.Mesh(g,mat);mesh.receiveShadow=true;scene.add(mesh);
  }
  function verge(scene,mode) {
    const rand=rng(107+mode), positions=[],colors=[];
    const dark=new T.Color(0x283915),tip=new T.Color();
    const palette=(mode?[0xbcbe50,0x91a142,0xe1ba61,0x738e38]:[0xb5c74c,0x92b143,0x659545,0x4a772e]);
    function vertex(x,y,z,color) {positions.push(x,y,z);colors.push(color.r,color.g,color.b);}
    const bits=new window.CubiniParts.Part(),m=new T.MeshLambertMaterial({vertexColors:true});
    const rock=new T.IcosahedronGeometry(1,0);
    for(let i=0;i<1800;i++){
      const x=rand()*32-16,z=rand()*10-5;
      const trail=abs(z)<1.24;
      if(mode&&trail&&abs(x)>5.2)continue;
      const y=surface(mode,x,z);
      if(y<-2.96)continue;
      const size=(trail?.036:.24)*(.14+rand()**3);
      const col=[0x7f735d,0xab9577,0x504837,0x9d896e][i%4];
      bits.add(rock.clone().scale(size*1.3,size*.66,size),m,col,x,y-.009,z,.2,rand()*6,rand()*.43);
    }
    for(let i=0;i<8700;i++){
      const x=rand()*31-15.5,z=rand()*12.4-6.2;
      if(!mode && abs(z)<1.32+.22*sin(x*2.1))continue;
      const y=surface(mode,x,z);
      if(y<-.38)continue;
      const h=(.1+.37*rand()**2)*fade(mode?.1:1.02,2.25,abs(z));
      const small=mode&&abs(z)<1.35;
      if(small && abs(x)>5.6 && abs(abs(z)-M.Z)<.17)continue;
      tip.set(palette[i%4]).multiplyScalar(.64+rand()*.58);
      for(let n=0;n<6;n++){
        const a=rand()*6.28,dx=cos(a),dz=sin(a),l=(.3+rand()*.72)*h+.028;
        const px=x+.09*dx,pz=z+.09*dz,w=.014+.018*rand();
        vertex(px-dz*w,y-.035,pz+dx*w,dark);
        vertex(px+dz*w,y-.035,pz-dx*w,dark);
        vertex(px+l*.67*dx,y+l,pz+l*.67*dz,tip);
      }
      if(!small && i%31===0 && abs(z)<4.7){
        bits.add(rock.clone().scale(.045,.032,.045),m,i%2?0xffbf31:0xfff8db,x,y+h*.77,z);
      }
    }
    const stones=bits.build();stones.children[0].receiveShadow=true;scene.add(stones);
    const g=new T.BufferGeometry();
    g.setAttribute("position",new T.Float32BufferAttribute(positions,3));
    g.setAttribute("color",new T.Float32BufferAttribute(colors,3));
    g.computeVertexNormals();
    const driver={value:new T.Vector4(0,0,0,0)};
    const mat=new T.MeshLambertMaterial({vertexColors:true,side:T.DoubleSide});
    mat.onBeforeCompile=shader=>{
      shader.uniforms.windSource=driver;
      shader.vertexShader="uniform vec4 windSource;\n"+shader.vertexShader.replace("#include <begin_vertex>",`
        #include <begin_vertex>
        vec2 delta=position.xz-windSource.xy;
        float weight=windSource.z*exp(-dot(delta,delta)*.43);
        float motion=step(.09,color.g);
        transformed.xz += motion * (.032*vec2(sin(position.z*4.+windSource.w*3.),.4)
          + .36*weight*normalize(delta+vec2(.001)));
        transformed.y-=motion*.12*weight;
      `);
    };
    const grass=new T.Mesh(g,mat);grass.receiveShadow=true;scene.add(grass);
    return driver.value;
  }
  function table(scene) {
    scene.background=new T.Color(0x142537);
    scene.fog=new T.FogExp2(0x142332,.031);
    const c=document.createElement("canvas");c.width=c.height=1024;
    const ctx=c.getContext("2d");
    ctx.fillStyle="#182a39";ctx.fillRect(0,0,1024,1024);
    for(let i=0;i<1024;i+=32){
      ctx.fillStyle=i%256?"#2e3e4c":"#465865";
      ctx.fillRect(i,0,1,1024);ctx.fillRect(0,i,1024,1);
      if(i%128===0){
        ctx.fillStyle="#728390";
        for(let j=0;j<1024;j+=128){
          ctx.fillRect(i-6,j,13,1);ctx.fillRect(i,j-6,1,13);
        }
      }
    }
    const tex=new T.CanvasTexture(c);
    tex.wrapS=tex.wrapT=T.RepeatWrapping;tex.repeat.set(8,8);tex.anisotropy=4;
    tex.colorSpace=T.SRGBColorSpace;
    const mat=new T.MeshStandardMaterial({map:tex,bumpMap:grain(1),bumpScale:.004,roughness:.72,metalness:.18});
    const floor=new T.Mesh(new T.PlaneGeometry(48,48),mat);
    floor.rotation.x=-PI/2;floor.receiveShadow=true;scene.add(floor);
    const elements=new window.CubiniParts.Part();
    const paint=new T.MeshBasicMaterial({vertexColors:true});
    for(let i=-110;i<=110;i++){
      const w=i%10===0?.13:.05;
      elements.box(paint,i%10?0x849da7:0xff963c,i*.12,.003,2.05,.01,.004,w);
    }
    for(const s of [-1,1]){
      elements.box(paint,0x5daab8,0,.003,2.22*s,27,.002,.009);
      for(let j=-6;j<=6;j++){
        elements.box(paint,0x17293b,j*2.6,2.7,10*s,2.57,5.4,.16);
        elements.box(paint,0x486582,j*2.6,1.99,10*s,2.45,.035,.16);
      }
    }
    scene.add(elements.build());
  }
  // 局部贴地网格只补近距离遮蔽。真实轮廓投影由定向光的深度贴图产生。
  function contact(scene,mode) {
    const n=8,g=new T.PlaneGeometry(1,1,n,n);
    const mesh=new T.Mesh(g,new T.ShaderMaterial({
      transparent:true,depthWrite:false,side:T.DoubleSide,
      uniforms:{strength:{value:0}},
      vertexShader:"varying vec2 v; void main(){v=uv;gl_Position=projectionMatrix*modelViewMatrix*vec4(position,1.);}",
      fragmentShader:"varying vec2 v;uniform float strength; void main(){vec2 d=v-.5;gl_FragColor=vec4(.01,.015,.02,strength*max(0.,exp(-dot(d,d)*16.)-.02));}"
    }));
    mesh.frustumCulled=false;
    const pos=g.attributes.position;scene.add(mesh);
    return (x,z,w,d,opacity)=>{
      mesh.visible=opacity>.015;
      if(!mesh.visible)return;
      mesh.material.uniforms.strength.value=opacity;
      for(let j=0;j<=n;j++)for(let i=0;i<=n;i++){
        const a=x+w*(i/n-.5), b=z+d*(j/n-.5);
        pos.setXYZ(j*(n+1)+i,a,surface(mode,a,b)+.008,b);
      }
      pos.needsUpdate=true;
    };
  }
  window.CubiniGround=function(scene,mode){
    let wind;
    if(mode===1)table(scene);
    else{
      terrain(scene,mode);
      window.CubiniLandscape(scene,mode,(x,z)=>height(mode,x,z));
      wind=verge(scene,mode);
    }
    // 轮胎落地时向后抛起细土。粒子初值只依赖序号，拖动时间轴也能还原同一帧。
    let chips;
    if(mode===0){
      chips=new T.InstancedMesh(new T.IcosahedronGeometry(1,0),
        new T.MeshLambertMaterial({color:0xb5936a}),40);
      chips.frustumCulled=false;
      scene.add(chips);
    }
    const bit=new T.Object3D();
    const pads=Array.from({length:mode===1?9:3},()=>contact(scene,mode));
    return (frames,t)=>{
      for(const [i,f] of frames.entries()){
        const h=f.y-surface(mode,f.x,f.z),air=f.wheels[0].air;
        pads[3*i](f.x,f.z,2.24,2.24,max(0,.55-.28*h));
        f.wheels.forEach((w,j)=>{
          const x=w.touch??w.x;
          pads[3*i+1+j](x,w.touchZ??w.z,.77,.53,.85*max(0,1-3*w.air));
        });
        if(chips){
          for(let j=0;j<chips.count;j++){
            const life=.28+.13*sin(j*9),age=((t+j*1.712)%life);
            const prev=M.sample(0,t-age), w=prev.wheels[j%2];
            const vx=.73+.28*cos(j*23),vz=.36*sin(j*32);
            const x=w.x-age*vx-.07,z=w.z+vz*age;
            const base=surface(0,w.x,w.z);
            const y=base+age*(life-age)*4.7;
            const visible=w.air<.004&&prev.speed>1.55&&y>surface(0,x,z);
            bit.position.set(x,y,z);bit.rotation.set(age*8,j,j*11);
            bit.scale.setScalar(visible?(.013+.007*sin(j*8))*(1-age/life):0);
            bit.updateMatrix();chips.setMatrixAt(j,bit.matrix);
          }
          chips.instanceMatrix.needsUpdate=true;
        }
        if(wind)wind.set(f.x,f.z,mode===2?f.thrust*Math.exp(-air*.78):.5,t);
      }
    };
  };
})(window.THREE,window.CubiniMotion);

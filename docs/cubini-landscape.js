/* Cubini · 森林与河谷远景。与近景共用坐标、光照和地形边界。 */
(() => {
  "use strict";
  const T = window.THREE;
  const TAU = Math.PI * 2;
  const {sin, cos, abs, min, max, floor, hypot} = Math;
  const smooth = (a, b, t) => T.MathUtils.smoothstep(t, a, b);
  const mix = (a, b, u) => a + u * (b - a);
  const color = hex => new T.Color(hex);

  // 二维连续噪声只在建模时采样，拖动时间轴不会让树木或山脊跳动。
  function noise(x, z) {
    const i = floor(x), j = floor(z);
    const u = smooth(0, 1, x - i), v = smooth(0, 1, z - j);
    function sample(a, b) {
      const f = sin(131.57 * a + 37.13 * b) * 43758.5453;
      return f - floor(f);
    }
    const low = mix(sample(i, j), sample(i + 1, j), u);
    const high = mix(sample(i, j + 1), sample(i + 1, j + 1), u);
    return mix(low, high, v);
  }

  const grain = `
    float hash(vec2 p) {
      vec3 q = fract(p.xyx * vec3(.1031,.11369,.13787));
      q += dot(q, q.yzx + 19.19);
      return fract((q.x + q.y) * q.z);
    }
    float noise2(vec2 p) {
      vec2 i = floor(p);
      vec2 t = fract(p);
      t = t*t*(3.-2.*t);
      return mix(mix(hash(i),hash(i+vec2(1.,0.)),t.x),
                 mix(hash(i+vec2(0.,1.)),hash(i+vec2(1.,1.)),t.x),t.y);
    }
  `;
  const atmosphere = grain + `
    varying vec3 vPositionWorld;
    uniform vec3 horizon;
    uniform vec3 zenith;
    uniform float density;
    const vec3 sun = normalize(vec3(-5., 1.55, -4.));
    vec3 daylight(vec3 ray) {
      float facing = max(dot(ray, sun), 0.);
      vec3 sky = mix(horizon, zenith, smoothstep(.0,.48,ray.y));
      return sky + vec3(1.,.51,.18)*(pow(facing, 8.)*.73 +
        pow(facing, 100.)*2. + pow(facing, 1600.)*8.);
    }
  `;

  function skyAndWater(scene, alpine) {
    const uniforms = {
      horizon: {value: color(alpine ? 0xffbe94 : 0xfaeaca)},
      zenith: {value: color(alpine ? 0x4584b1 : 0x6caed5)},
      density: {value: scene.fog.density},
    };
    // 天穹随相机平移，深度固定为远平面，几何遮挡由深度缓冲处理。
    const dome = new T.Mesh(new T.SphereGeometry(1, 32, 18),
      new T.ShaderMaterial({
        uniforms, side: T.BackSide, depthWrite: false,
        vertexShader: `
          varying vec3 vPositionWorld;
          void main() {
            vPositionWorld = position;
            vec3 direction=mat3(viewMatrix)*position;
            if(isOrthographic)direction*=12.;
            gl_Position = (projectionMatrix * vec4(direction, 1.)).xyww;
          }`,
        fragmentShader: atmosphere + `
          void main() {
            vec3 ray = normalize(vPositionWorld);
            vec3 light = daylight(ray);
            vec2 p = vec2(1.8,3.5)*ray.xz / max(.06,ray.y+.08);
            float n = .54*noise2(p)+.27*noise2(p*2.3)+.13*noise2(p*5.)+.06*noise2(p*11.);
            float cloud = smoothstep(.44,.69,n)*smoothstep(.04,.25,ray.y);
            light += cloud * vec3(.7,.49,.34);
            gl_FragColor = vec4(light,1.);
            #include <tonemapping_fragment>
            #include <colorspace_fragment>
          }`,
      }));
    dome.frustumCulled = false;
    dome.renderOrder = 10;
    scene.add(dome);
    if (!alpine) return;

    // 水面和山谷使用同一高度基准。波纹在世界坐标采样，镜面高光随视角移动。
    const water = new T.Mesh(new T.PlaneGeometry(160, 185),
      new T.ShaderMaterial({
        uniforms,
        vertexShader: `
          varying vec3 vPositionWorld;
          void main() {
            vec4 world = modelMatrix * vec4(position,1.);
            vPositionWorld = world.xyz;
            gl_Position = projectionMatrix * viewMatrix * world;
          }`,
        fragmentShader: atmosphere + `
          void main() {
            vec3 view = vPositionWorld - cameraPosition;
            vec3 dir = normalize(view);
            vec2 p = vPositionWorld.xz;
            float d = length(view);
            float broad = noise2(p*vec2(1.1,3.2));
            float ripples = noise2(p*vec2(5.,23.)+broad);
            vec3 n = normalize(vec3(broad*.12-.06, 1., ripples*.15-.075));
            vec3 r = reflect(dir,n);
            vec3 base = mix(vec3(.009,.064,.092),vec3(.021,.25,.27),.54+broad*.42);
            float fresnel = pow(1.-max(0.,-dir.y),4.);
            vec3 light = mix(base,daylight(r),.085+.57*fresnel);
            float band = pow(max(0.,dot(r,sun)),140.);
            light += vec3(2.5,1.48,.56)*band*(.12+smoothstep(.54,.8,ripples));
            light = mix(horizon, light, exp(-density*density*d*d));
            gl_FragColor = vec4(light,1.);
            #include <tonemapping_fragment>
            #include <colorspace_fragment>
          }`,
      }));
    water.position.y = window.CubiniMotion.water;
    water.rotation.x = -Math.PI / 2;
    scene.add(water);
  }
  // 从世界坐标生成岩壁细节和树皮纵纹，不依赖平面背景图或网络贴图。
  function terrainMaterial(isBark) {
    const material = new T.MeshLambertMaterial({
      vertexColors:true,side:isBark ? T.DoubleSide : T.FrontSide,
    });
    material.customProgramCacheKey = () => isBark ? "cubini-bark" : "cubini-cliff";
    material.onBeforeCompile = shader => {
      shader.vertexShader = "varying vec3 terrainPoint;\n"+shader.vertexShader.replace(
        "#include <begin_vertex>", "#include <begin_vertex>\n terrainPoint = position;"
      );
      const detail = isBark ? `
        vec2 uv = vec2(dot(terrainPoint.xz,vec2(.71,.84)),terrainPoint.y);
        float stria = noise2(uv*vec2(34.,3.));
        float lichen = noise2(terrainPoint.xz*3.+terrainPoint.y);
        float leaf = noise2(terrainPoint.xy*vec2(21.,18.)+terrainPoint.z*17.);
        if (diffuseColor.g > 1.12*diffuseColor.r && leaf<.33) discard;
        diffuseColor.rgb *= .47+.78*stria+.35*lichen;
        diffuseColor.rgb += vec3(.094,.062,.015)*smoothstep(.42,.72,lichen)*stria*leaf;
      ` : `
        vec2 st = terrainPoint.xz + vec2(.44,.51)*terrainPoint.y;
        float n0 = noise2(st*.71);
        float n1 = noise2(vec2(terrainPoint.z+terrainPoint.x,terrainPoint.y)*4.+n0);
        float n2 = noise2((terrainPoint.xz-terrainPoint.y*.6)*16. + n1);
        float ridge = smoothstep(.27,.81,n0*.48+n1*.34+n2*.18);
        diffuseColor.rgb *= .37+ridge*.97+n2*.34;
      `;
      shader.fragmentShader = "varying vec3 terrainPoint;\n"+grain+shader.fragmentShader
        .replace("#include <color_fragment>", "#include <color_fragment>\n"+detail);
    };
    return material;
  }

  // 河道沿 z 延伸，两岸先成近丘，再由三条不同走向的山脊围住远景。
  function elevation(x, z, alpine) {
    const r = hypot(x, z);
    const rolling = noise(x*.13, z*.11);
    const rough = noise(x*.41,z*.35);
    if (!alpine) {
      return smooth(10,36,r) * (1.1+5*noise(x*.08,z*.07)+1.7*rolling+.46*rough);
    }
    const bend = sin((abs(z)-12)*.116);
    const bank = abs(x + 6.3*bend + 2.4*sin(.26*z)) - 4.2 - 3*noise(.03*x,.08*z);
    const coast = smooth(-2.3, 7.5, bank);
    const hill = 2.2*rolling + 1.7*rough + 2.3*noise(x*.053,z*.085);
    const river = -4.1 + coast * (2.1 + hill * smooth(-1.3,10,bank));
    const fold = (a, b) => 1 - abs(2*noise(a,b)-1);
    const ridge = fold(x*.048,z*.054) + .53*fold(-z*.115,x*.09)
      + .26*fold(x*.26,z*.18) + .14*rough;
    const edge = r + 6*sin(x*.12) + 4*cos(z*.18);
    const middle = 3.2 * smooth(24,42,edge) * (1-smooth(42,54,edge));
    const high = 10.8 * smooth(43,63,edge) * (1-smooth(65,81,edge));
    const far = 13.6 * smooth(70,93,edge) * (1-smooth(100,119,edge));
    const rock = (middle+high+far)*(.19+.56*ridge);
    return river + rock * mix(.54+.46*coast,1,smooth(36,56,r));
  }

  function terrain(scene, alpine, height) {
    const positions = [], colors = [], faces = [], samples = [];
    const rock = color(0x2c3c50), warm = color(0xa67c67), ice = color(0xfff1dc);
    const pines = color(0x0c2b30), grass = color(alpine ? 0x517345 : 0x596034);
    const needles = color(0x373522);
    // 从近景矩形四条边等距采样，再逐圈过渡到圆形远景。
    const boundary = [];
    for (let i=0;i<80;i++) boundary.push([-20+.5*i,-11]);
    for (let i=0;i<44;i++) boundary.push([20,-11+.5*i]);
    for (let i=0;i<80;i++) boundary.push([20-.5*i,11]);
    for (let i=0;i<44;i++) boundary.push([-20,11-.5*i]);
    const count = boundary.length, rows = alpine ? 77 : 30;
    for (const [x,z] of boundary) samples.push(height(x,z));

    for (let j=0;j<=rows;j++) {
      const t = (j/rows)**1.32;
      for (let i=0;i<count;i++) {
        const [bx,bz] = boundary[i];
        const end = (alpine ? 122 : 59) / hypot(bx,bz);
        const x = bx*mix(.991,end,t), z = bz*mix(.988,end,t);
        const gap = hypot(x-bx,z-bz);
        const y = mix(samples[i]-.012,elevation(x,z,alpine),smooth(0,6,gap));
        positions.push(x,y,z);
        const grain = noise(x*.52,z*.62);
        const tint = grass.clone().lerp(alpine ? pines : needles, .28+grain*.55);
        if (alpine) {
          const stone = rock.clone().lerp(warm,grain);
          tint.lerp(stone,smooth(3,6,y+2*grain));
          tint.lerp(ice,smooth(7,12,y+grain*5-1.7+sin(.89*x+.35*z)));
        }
        tint.multiplyScalar(.73+.36*noise(x*.15,z*.2));
        colors.push(tint.r,tint.g,tint.b);
        if (j>0) {
          const k = j*count+i, n = j*count+(i+1)%count;
          faces.push(k-count,n-count,k,n-count,n,k);
        }
      }
    }
    const land = new T.BufferGeometry();
    land.setAttribute("position",new T.Float32BufferAttribute(positions,3));
    land.setAttribute("color",new T.Float32BufferAttribute(colors,3));
    land.setIndex(faces);
    land.computeVertexNormals();
    const ground = new T.Mesh(land,terrainMaterial(false));
    ground.name = "远山与河岸";
    scene.add(ground);

    // 在外圈真实三角形内插值放置树根，避免算法曲面与离散网格间的悬空。
    return (row, fraction, u, v) => {
      const sector = floor(fraction*count);
      const a = row*count+sector, b = row*count+(sector+1)%count;
      const k = u+v<=1 ? [a,b,a+count] : [b+count,a+count,b];
      const w = u+v<=1 ? [1-u-v,u,v] : [u+v-1,1-u,1-v];
      return [0,1,2].map(j => k.reduce((s,i,p) => s + positions[3*i+j]*w[p],0));
    };
  }
  function forest(scene, alpine, height, groundPoint) {
    let seed = 314159;
    const random = () => {
      seed = (Math.imul(seed,1664525) + 1013904223) >>> 0;
      return seed / 4294967296;
    };
    const positions = [], colors = [];
    function point(p, c, k) {
      positions.push(p[0],p[1],p[2]);
      colors.push(c.r*k,c.g*k,c.b*k);
    }
    function ring(x,y,z,r,angle) {
      return [x+r*cos(angle),y,z+r*sin(angle)];
    }
    const dark = color(0x103633), young = color(0x668b35);
    const bark = color(0x66513a), moss = color(0x394121);

    function trunk(x,y,z,h,r,detailed) {
      const steps = detailed ? 18 : 6;
      const lean = (random()-.5)*r;
      const spot = moss.clone().lerp(bark,.39+.61*random());
      const layers = detailed ? [0,.09,.42,.89] : [0,.72];
      let prev = null;
      for (const v of layers) {
        const band = [];
        for (let j=0;j<steps;j++) {
          const rad = r * (v ? 1-.88*v : 1.65) * (.91+.18*random());
          band.push(ring(x+v*lean,y+h*v,z,rad,TAU*j/steps));
        }
        if (prev) for (let j=0;j<steps;j++) {
          const next = (j+1)%steps, k=.35+random()*.72;
          point(prev[j],spot,k*.62); point(band[j],spot,k); point(band[next],spot,k);
          point(prev[j],spot,k*.62); point(band[next],spot,k); point(prev[next],spot,k*.62);
        }
        prev = band;
      }
    }

    function tree(x,y,z,h,level) {
      const crown = (.094+random()*.092)*h;
      const needle = dark.clone().lerp(young,random()**2*.86);
      const shift = random()*TAU;
      const layers = level===2 ? 10 : 6, sides = level===2 ? 13 : 8;
      const base = (alpine ? .10 : .22)+.22*random();
      if (level === 0) {
        // 小株矮柏与远树的冠层落到山坡内，避免简化模型出现漂浮的树尖。
        const r = crown*1.15;
        for (let i=0;i<3;i++) {
          const a = shift + TAU*i/3;
          const p = ring(x,y-.12*h,z,r,a);
          const q = ring(x,y-.12*h,z,r,a+TAU/3);
          const left = ring(x,y+.36*h,z,r*.85,a-.15);
          const right = ring(x,y+.36*h,z,r*.85,a-.15+TAU/3);
          point([x,y+.68*h,z],needle,.90); point(q,needle,.47); point(p,needle,.33);
          point([x,y+h,z],needle,1.4); point(right,needle,.6); point(left,needle,.64);
        }
        return;
      }
      trunk(x,y-h*.05,z,h,h*(alpine ? .022 : .024),level===2);
      // 交错扇形枝簇与下垂枝梢，每层放射方向不同，近树再分出细枝。
      for (let i=0;i<layers;i++) {
        const v = i/layers;
        const leaf = y + h*mix(base,1,v);
        const spread = crown*(1-v*.84);
        const top = [x,min(y+h,leaf+h*.21),z];
        const offset = shift+i*2.4;
        const baseLight = .56+.65*v;
        for (let j=0;j<sides;j++) {
          const a = offset+TAU*j/sides, da = TAU/sides;
          const reach = spread*(.79+.36*random());
          const edge = leaf - h*(1-v)*.09*random();
          const tip = ring(x,edge,z,reach,a);
          const left = ring(x,leaf,z,spread*.61,a-.52*da);
          const right = ring(x,leaf,z,spread*.64,a+.52*da);
          const k = baseLight*(.64+.48*random());
          point(top,needle,k*.4); point(tip,needle,k*1.23); point(left,needle,k);
          point(top,needle,k*.4); point(right,needle,k*.8); point(tip,needle,k*1.23);
          if (level===2) {
            const fork=ring(x,leaf+h*.04,z,reach*.54,a);
            const lower=ring(x,edge-h*.046,z,reach*.94,a+da*.24);
            const upper=ring(x,edge+h*.026,z,reach*1.1,a-da*.15);
            point(fork,needle,k*.4); point(upper,needle,k*1.43); point(tip,needle,k);
            point(fork,needle,k*.4); point(tip,needle,k); point(lower,needle,k*.73);
          }
        }
      }
    }

    // 近处树木避开环绕相机的轨迹和机器人行进走廊。
    for (let side of [-1,1]) {
      for (let i=0;i<(alpine ? 105 : 32);i++) {
        const x = (random()-.5)*39;
        const z = side*((alpine ? 7.2 : 7.6)+random()*3.1);
        const y = height(x,z);
        if (alpine && y < -2.9) continue;
        tree(x,y,z,alpine ? .35+random()*1.5 : 4.6+random()*7,i%(alpine ? 12 : 3) ? 1 : 2);
      }
    }
    const total = alpine ? 6100 : 950;
    for (let i=0;i<total;i++) {
      const row = floor(random()*(alpine ? 40 : 23));
      const [x,y,z] = groundPoint(row,random(),random(),random());
      if (alpine && (y < -2.85 || y>5.2 || noise(x*.15,z*.19)<.29)) continue;
      const h = (alpine ? .85 : 4.8)*(.30+random());
      const detail = row<5 && i%(alpine ? 22 : 3)===0 ? 1 : 0;
      tree(x,y,z,h,detail);
    }
    if (!alpine) {
      // 路肩灌木由多簇宽叶组成。在真实世界中摆放，低机位与高机位呈现不同轮廓。
      for (let i=0;i<360;i++) {
        const x = random()*39-19.5, z = (i%2 ? 1 : -1)*(6.85+random()*3.7);
        const y = height(x,z), size=.28+.86*random();
        const shade = dark.clone().lerp(young,.38+.52*random());
        for (let j=0;j<12;j++) {
          const a=j*2.4;
          const r=size*(.24+random()*.38), up=size*(.28+random()*.6);
          const left=ring(x,y+up*.7,z,r*.45,a-.32);
          const right=ring(x,y+up*.74,z,r*.6,a+.35);
          point([x,y-.025,z],shade,.16); point(right,shade,.66); point(left,shade,.72);
          point(left,shade,.72); point(right,shade,.66);
          point(ring(x,y+up,z,r,a),shade,1.38);
        }
      }
      for (let i=0;i<94;i++) {
        const x = random()*39-19.5, z = (i%2 ? 1 : -1)*(7.4+random()*3.5);
        const h = .4+random()*2.7;
        tree(x,height(x,z),z,h,1);
      }
    }
    const geo = new T.BufferGeometry();
    geo.setAttribute("position",new T.Float32BufferAttribute(positions,3));
    geo.setAttribute("color",new T.Float32BufferAttribute(colors,3));
    geo.computeVertexNormals();
    const mesh = new T.Mesh(geo,terrainMaterial(true));
    mesh.name = "林木";
    scene.add(mesh);
  }

  // 0 为森林，2 为河谷。height 由近景传入，单位与主机和轮轴一致。
  window.CubiniLandscape = function(scene, mode, height) {
    const alpine = mode===2;
    scene.fog = new T.FogExp2(alpine ? 0xc3c6cf : 0xb8c0a3, alpine ? .016 : .049);
    skyAndWater(scene,alpine);
    const groundPoint = terrain(scene,alpine,height);
    forest(scene,alpine,height,groundPoint);
  };
})();

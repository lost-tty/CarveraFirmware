// WebGL for the view: lit solids from boxes, cylinders and discs, and coloured lines, each a
// buffer drawn with an offset, so a part that moves (the head) is built once.
const MESH_VS = 'attribute vec3 p,n;attribute vec4 c;uniform mat4 mvp;uniform vec3 off;varying vec4 vc;void main(){gl_Position=mvp*vec4(p+off,1.);vc=vec4(c.rgb*(.42+.48*max(dot(n,vec3(-.354,-.556,.758)),0.)+.12*abs(n.z)),c.a);}';
const LINE_VS = 'attribute vec3 p;attribute vec4 c;uniform mat4 mvp;uniform vec3 off;varying vec4 vc;void main(){gl_Position=mvp*vec4(p+off,1.);vc=c;}';
const FS = 'precision mediump float;varying vec4 vc;void main(){gl_FragColor=vc;}';
const HMAP_VS = 'attribute vec3 p,n;uniform mat4 mvp;uniform vec3 mn,sz;varying vec3 vU,vN;void main(){gl_Position=mvp*vec4(p,1.);vU=(p-mn)/sz;vN=n;}';
const HMAP_FS = 'precision highp float;uniform sampler2D tx;uniform vec3 sz,dr;uniform vec2 px;varying vec3 vU,vN;' +
  'float H(vec2 u){vec4 t=texture2D(tx,clamp(u,0.,1.));return(t.a*65280.+t.r*255.)/65535.;}' +
  'float E(float v,float d){return abs(d)>1e-6?(step(0.,d)-v)/d:1e9;}' +
  'void main(){float h0=H(vU.xy);vec3 n=vN,uc=vec3(.56,.48,.36),col=vN.z>.5?uc:vec3(.46,.39,.30);' +
  'if(h0<=.0005||vU.z>h0+1e-4){vec3 d=dr/sz;' +
  'float tm=max(min(E(vU.x,d.x),min(E(vU.y,d.y),E(vU.z,d.z))),0.),dt=tm/80.,t=0.,tp=0.;bool hit=false;' +
  'for(int i=1;i<=80;i++){t=dt*float(i);vec3 q=vU+d*t;float hq=H(q.xy);if(hq>.0005&&q.z<=hq){hit=true;break;}tp=t;}' +
  'if(!hit)discard;' +
  'for(int i=0;i<5;i++){float m=.5*(tp+t);vec3 q=vU+d*m;float hq=H(q.xy);if(hq>.0005&&q.z<=hq)t=m;else tp=m;}' +
  'vec3 q=vU+d*t;vec2 u=q.xy;float dx=(H(u+vec2(px.x,0.))-H(u-vec2(px.x,0.)))*sz.z/(2.*px.x*sz.x);' +
  'float dy=(H(u+vec2(0.,px.y))-H(u-vec2(0.,px.y)))*sz.z/(2.*px.y*sz.y);' +
  'n=normalize(vec3(-dx,-dy,1.));col=q.z<.998?vec3(.84,.78,.65):uc;}' +
  'float l=.42+.48*max(dot(n,vec3(-.354,-.556,.758)),0.)+.12*abs(n.z);gl_FragColor=vec4(col*l,1.);}';

export const EMPTY = new Float32Array(0);

// 12-edge 3D wireframe box line buffer (stride 7: x, y, z, r, g, b, a).
export function boxLines(lo, hi, col) {
  const [x0, y0, z0] = lo, [x1, y1, z1] = hi;
  const p = [
    [x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0],
    [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1],
  ];
  const out = [];
  const seg = (a, b) => out.push(a[0], a[1], a[2], ...col, b[0], b[1], b[2], ...col);
  for (let i = 0; i < 4; i++) {
    seg(p[i], p[(i + 1) % 4]);
    seg(p[i + 4], p[(i + 1) % 4 + 4]);
    seg(p[i], p[i + 4]);
  }
  return new Float32Array(out);
}

const COLOURS = {
  mdf: [0.19, 0.20, 0.24, 1], hole: [0.10, 0.11, 0.13, 1], anchor: [0.62, 0.52, 0.28, 1],
  frame: [0.26, 0.28, 0.33, 1], metal: [0.48, 0.52, 0.60, 1],
  stock: [0.36, 0.32, 0.26, 0.38], keepout: [0.95, 0.24, 0.22, 0.16],
};

// solids as triangles: x y z, normal, rgba per vertex
export function solids(parts) {
  const out = [];
  const tri = (a, b, c, n, col) => {
    for (const v of [a, b, c]) out.push(v[0], v[1], v[2], n[0], n[1], n[2], ...col);
  };
  const quad = (a, b, c, d, n, col) => {
    tri(a, b, c, n, col);
    tri(a, c, d, n, col);
  };
  for (const p of parts) {
    const col = Array.isArray(p.colour) ? p.colour : COLOURS[p.colour] || COLOURS.metal;
    if (p.kind === 'box') {
      const [x0, y0, z0] = p.min, [x1, y1, z1] = p.max;
      quad([x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1], [0, 0, 1], col);
      quad([x0, y0, z0], [x0, y1, z0], [x1, y1, z0], [x1, y0, z0], [0, 0, -1], col);
      quad([x0, y0, z0], [x1, y0, z0], [x1, y0, z1], [x0, y0, z1], [0, -1, 0], col);
      quad([x1, y1, z0], [x0, y1, z0], [x0, y1, z1], [x1, y1, z1], [0, 1, 0], col);
      quad([x0, y1, z0], [x0, y0, z0], [x0, y0, z1], [x0, y1, z1], [-1, 0, 0], col);
      quad([x1, y0, z0], [x1, y1, z0], [x1, y1, z1], [x1, y0, z1], [1, 0, 0], col);
    } else if (p.kind === 'xcyl') {
      // lying along X from its near end's centre
      const N = 32, [x0, cy, cz] = p.at, x1 = x0 + p.h;
      for (let i = 0; i < N; i++) {
        const a0 = i / N * 2 * Math.PI, a1 = (i + 1) / N * 2 * Math.PI;
        const e0 = [cy + p.r * Math.cos(a0), cz + p.r * Math.sin(a0)];
        const e1 = [cy + p.r * Math.cos(a1), cz + p.r * Math.sin(a1)];
        const nm = [0, Math.cos((a0 + a1) / 2), Math.sin((a0 + a1) / 2)];
        quad([x0, e0[0], e0[1]], [x0, e1[0], e1[1]], [x1, e1[0], e1[1]], [x1, e0[0], e0[1]], nm,
             col);
        tri([x0, cy, cz], [x0, e1[0], e1[1]], [x0, e0[0], e0[1]], [-1, 0, 0], col);
        tri([x1, cy, cz], [x1, e0[0], e0[1]], [x1, e1[0], e1[1]], [1, 0, 0], col);
      }
    } else {
      // a disc lies flat; a cylinder stands on its bottom centre
      const N = p.kind === 'disc' ? 12 : 24, [cx, cy, cz] = p.at, h = p.h || 0;
      for (let i = 0; i < N; i++) {
        const a0 = i / N * 2 * Math.PI, a1 = (i + 1) / N * 2 * Math.PI;
        const e0 = [cx + p.r * Math.cos(a0), cy + p.r * Math.sin(a0)];
        const e1 = [cx + p.r * Math.cos(a1), cy + p.r * Math.sin(a1)];
        tri([cx, cy, cz + h], [e0[0], e0[1], cz + h], [e1[0], e1[1], cz + h], [0, 0, 1], col);
        if (p.kind === 'disc') continue;
        tri([cx, cy, cz], [e1[0], e1[1], cz], [e0[0], e0[1], cz], [0, 0, -1], col);
        const nm = [Math.cos((a0 + a1) / 2), Math.sin((a0 + a1) / 2), 0];
        quad([e0[0], e0[1], cz], [e1[0], e1[1], cz], [e1[0], e1[1], cz + h],
             [e0[0], e0[1], cz + h], nm, col);
      }
    }
  }
  return new Float32Array(out);
}

// 2D top-down wireframe outlines for parts: crisp lines on the dark background
export function wireframe(parts) {
  const out = [];
  const seg = (x0, y0, x1, y1, z, col) => out.push(x0, y0, z, ...col, x1, y1, z, ...col);
  const rect = (x0, y0, x1, y1, z, col) => {
    seg(x0, y0, x1, y0, z, col); seg(x1, y0, x1, y1, z, col);
    seg(x1, y1, x0, y1, z, col); seg(x0, y1, x0, y0, z, col);
  };
  for (const p of parts) {
    const base = Array.isArray(p.colour) ? p.colour : COLOURS[p.colour] || COLOURS.metal;
    const col = p.colour === 'mdf' ? [0.32, 0.35, 0.42, 0.9]
              : p.colour === 'hole' ? [0.22, 0.24, 0.29, 0.55]
              : p.colour === 'stock' ? [0.68, 0.58, 0.42, 0.85]
              : p.colour === 'anchor' ? [0.95, 0.74, 0.30, 0.9]
              : p.colour === 'keepout' ? [0.95, 0.30, 0.25, 0.85]
              : [base[0], base[1], base[2], 0.75];
    if (p.kind === 'box') rect(p.min[0], p.min[1], p.max[0], p.max[1], p.max[2], col);
    else if (p.kind === 'xcyl') rect(p.at[0], p.at[1] - p.r, p.at[0] + p.h, p.at[1] + p.r, p.at[2], col);
    else {
      const N = 16, [cx, cy, z] = p.at, r = p.r;
      for (let i = 0; i < N; i++) {
        const a0 = i / N * 2 * Math.PI, a1 = (i + 1) / N * 2 * Math.PI;
        seg(cx + r * Math.cos(a0), cy + r * Math.sin(a0),
            cx + r * Math.cos(a1), cy + r * Math.sin(a1), z, col);
      }
    }
  }
  return new Float32Array(out);
}

export function renderer(canvas) {
  const gl = canvas.getContext('webgl', { antialias: true, alpha: true });
  if (!gl) return null;
  const program = (vs, fs) => {
    const p = gl.createProgram();
    for (const [type, src] of [[gl.VERTEX_SHADER, vs], [gl.FRAGMENT_SHADER, fs]]) {
      const s = gl.createShader(type);
      gl.shaderSource(s, src);
      gl.compileShader(s);
      gl.attachShader(p, s);
    }
    gl.linkProgram(p);
    return p;
  };
  const mesh = program(MESH_VS, FS), lines = program(LINE_VS, FS), hmapProg = program(HMAP_VS, HMAP_FS);
  gl.enable(gl.DEPTH_TEST);
  gl.depthFunc(gl.LEQUAL);
  gl.enable(gl.BLEND);
  gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
  gl.pixelStorei(gl.UNPACK_ALIGNMENT, 1);

  // A buffer of solids (stride 10) or of lines (stride 7), filled now and again later.
  const buffer = (data, isMesh) => {
    const b = { buf: gl.createBuffer(), count: 0, mesh: isMesh };
    set(b, data);
    return b;
  };
  const set = (b, data) => {
    gl.bindBuffer(gl.ARRAY_BUFFER, b.buf);
    gl.bufferData(gl.ARRAY_BUFFER, data, gl.DYNAMIC_DRAW);
    b.count = data.length / (b.mesh ? 10 : 7);
  };
  const hmapTex = () => {
    const tex = gl.createTexture(), T = gl.TEXTURE_2D;
    gl.bindTexture(T, tex);
    gl.texParameteri(T, gl.TEXTURE_MIN_FILTER, gl.NEAREST);
    gl.texParameteri(T, gl.TEXTURE_MAG_FILTER, gl.NEAREST);
    gl.texParameteri(T, gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE);
    gl.texParameteri(T, gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE);
    return { tex, w: 0, h: 0 };
  };
  const setHmap = (hm, h16, w, h, j0, j1) => {
    const T = gl.TEXTURE_2D, f = gl.LUMINANCE_ALPHA, t = gl.UNSIGNED_BYTE;
    gl.bindTexture(T, hm.tex);
    if (hm.w !== w || hm.h !== h) {
      gl.texImage2D(T, 0, f, w, h, 0, f, t, new Uint8Array(h16.buffer));
      hm.w = w; hm.h = h;
    } else if (j0 <= j1) {
      gl.texSubImage2D(T, 0, 0, j0, w, j1 - j0 + 1, f, t,
        new Uint8Array(h16.buffer, j0 * w * 2, (j1 - j0 + 1) * w * 2));
    }
  };
  const attrib = (p, name, size, stride, at) => {
    const loc = gl.getAttribLocation(p, name);
    if (loc < 0) return;
    gl.enableVertexAttribArray(loc);
    gl.vertexAttribPointer(loc, size, gl.FLOAT, false, stride * 4, at * 4);
  };

  const u = (pr, k) => gl.getUniformLocation(pr, k);
  // Each draw: {b, off = [0, 0, 0], depth = true}.
  const frame = (mvp, w, h, draws) => {
    gl.viewport(0, 0, w, h);
    gl.clearColor(0, 0, 0, 0);
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    for (const d of draws) {
      const first = d.first || 0;
      if (!d.b.count || first < 0 || first >= d.b.count) continue;
      const count = d.count != null ? Math.min(d.count, d.b.count - first) : d.b.count - first;
      if (count <= 0 || (d.hmap && !d.hmap.w)) continue;
      const p = d.hmap ? hmapProg : d.b.mesh ? mesh : lines;
      gl.useProgram(p);
      for (let i = 0; i < 3; i++) gl.disableVertexAttribArray(i);
      gl.uniformMatrix4fv(u(p, 'mvp'), false, d.mvp || mvp);
      gl.bindBuffer(gl.ARRAY_BUFFER, d.b.buf);
      attrib(p, 'p', 3, d.b.mesh ? 10 : 7, 0);
      if (d.hmap) {
        gl.uniform3fv(u(p, 'mn'), d.min);
        gl.uniform3fv(u(p, 'sz'), d.sz);
        gl.uniform3fv(u(p, 'dr'), d.dir);
        gl.uniform2f(u(p, 'px'), 1 / d.hmap.w, 1 / d.hmap.h);
        gl.bindTexture(gl.TEXTURE_2D, d.hmap.tex);
        attrib(p, 'n', 3, 10, 3);
        gl.enable(gl.CULL_FACE);
        gl.drawArrays(gl.TRIANGLES, first, count);
        gl.disable(gl.CULL_FACE);
        continue;
      }
      gl.uniform3fv(u(p, 'off'), d.off || [0, 0, 0]);
      if (d.b.mesh) {
        attrib(p, 'n', 3, 10, 3);
        attrib(p, 'c', 4, 10, 6);
      } else {
        attrib(p, 'c', 4, 7, 3);
      }
      if (d.depth === false) gl.disable(gl.DEPTH_TEST);
      const noMask = !d.b.mesh || d.depthWrite === false;
      if (noMask) gl.depthMask(false);
      gl.drawArrays(d.b.mesh ? gl.TRIANGLES : gl.LINES, first, count);
      if (noMask) gl.depthMask(true);
      gl.enable(gl.DEPTH_TEST);
    }
  };
  const destroy = () => gl.getExtension('WEBGL_lose_context')?.loseContext();
  return { buffer, set, hmapTex, setHmap, frame, destroy };
}

export async function createEngine(canvas) {
  const gl = canvas.getContext("webgl2", {
    preserveDrawingBuffer: true,
    antialias: true,
    alpha: false,
  });
  if (!gl) throw new Error("WebGL2 unavailable");

  const compile = (type, src, label) => {
    const s = gl.createShader(type);
    gl.shaderSource(s, src);
    gl.compileShader(s);
    if (!gl.getShaderParameter(s, gl.COMPILE_STATUS)) {
      throw new Error(`${label} compile error:\n${gl.getShaderInfoLog(s)}`);
    }
    return s;
  };

  const loadProg = async (vUrl, fUrl, name) => {
    const [vs, fs] = await Promise.all([
      fetch(vUrl).then((r) => r.text()),
      fetch(fUrl).then((r) => r.text()),
    ]);
    const prog = gl.createProgram();
    gl.attachShader(prog, compile(gl.VERTEX_SHADER, vs, `${name}.vert`));
    gl.attachShader(prog, compile(gl.FRAGMENT_SHADER, fs, `${name}.frag`));
    gl.linkProgram(prog);
    if (!gl.getProgramParameter(prog, gl.LINK_STATUS)) {
      throw new Error(`${name} link error:\n${gl.getProgramInfoLog(prog)}`);
    }
    return prog;
  };

  const [wasmBytes, shadowProg, bgProg, sceneProg, postProg] = await Promise.all([
    fetch("./engine/scene.wasm").then((r) => r.arrayBuffer()),
    loadProg("./engine/glsl/shadow.vert", "./engine/glsl/shadow.frag", "shadow"),
    loadProg("./engine/glsl/bg.vert", "./engine/glsl/bg.frag", "bg"),
    loadProg("./engine/glsl/scene.vert", "./engine/glsl/scene.frag", "scene"),
    loadProg("./engine/glsl/post.vert", "./engine/glsl/post.frag", "post"),
  ]);

  const { instance } = await WebAssembly.instantiate(wasmBytes, {});
  const wasm = instance.exports;

  // Dynamic mesh VAO/VBO/IBO (12 floats = 48 bytes per vertex)
  const meshVao = gl.createVertexArray();
  const vbo = gl.createBuffer();
  const ibo = gl.createBuffer();
  gl.bindVertexArray(meshVao);
  gl.bindBuffer(gl.ARRAY_BUFFER, vbo);
  gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, ibo);
  gl.enableVertexAttribArray(0); gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 48, 0);
  gl.enableVertexAttribArray(1); gl.vertexAttribPointer(1, 3, gl.FLOAT, false, 48, 12);
  gl.enableVertexAttribArray(2); gl.vertexAttribPointer(2, 2, gl.FLOAT, false, 48, 24);
  gl.enableVertexAttribArray(3); gl.vertexAttribPointer(3, 4, gl.FLOAT, false, 48, 32);

  const emptyVao = gl.createVertexArray();

  // Pass 1: 1024x1024 Depth Shadow Map FBO
  const shadowSize = 1024;
  const shadowTex = gl.createTexture();
  gl.bindTexture(gl.TEXTURE_2D, shadowTex);
  gl.texImage2D(gl.TEXTURE_2D, 0, gl.DEPTH_COMPONENT24, shadowSize, shadowSize, 0,
                gl.DEPTH_COMPONENT, gl.UNSIGNED_INT, null);
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.NEAREST);
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.NEAREST);
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE);
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE);

  const shadowFbo = gl.createFramebuffer();
  gl.bindFramebuffer(gl.FRAMEBUFFER, shadowFbo);
  gl.framebufferTexture2D(gl.FRAMEBUFFER, gl.DEPTH_ATTACHMENT, gl.TEXTURE_2D, shadowTex, 0);
  gl.drawBuffers([gl.NONE]);
  gl.readBuffer(gl.NONE);

  // Pass 2: Main Scene Color + Depth FBO
  const sceneTex = gl.createTexture();
  gl.bindTexture(gl.TEXTURE_2D, sceneTex);
  gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA8, canvas.width, canvas.height, 0,
                gl.RGBA, gl.UNSIGNED_BYTE, null);
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.LINEAR);
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.LINEAR);
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE);
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE);

  const sceneDepth = gl.createRenderbuffer();
  gl.bindRenderbuffer(gl.RENDERBUFFER, sceneDepth);
  gl.renderbufferStorage(gl.RENDERBUFFER, gl.DEPTH_COMPONENT24, canvas.width, canvas.height);

  const sceneFbo = gl.createFramebuffer();
  gl.bindFramebuffer(gl.FRAMEBUFFER, sceneFbo);
  gl.framebufferTexture2D(gl.FRAMEBUFFER, gl.COLOR_ATTACHMENT0, gl.TEXTURE_2D, sceneTex, 0);
  gl.framebufferRenderbuffer(gl.FRAMEBUFFER, gl.DEPTH_ATTACHMENT, gl.RENDERBUFFER, sceneDepth);
  gl.bindFramebuffer(gl.FRAMEBUFFER, null);

  const loc = {
    shLightVP: gl.getUniformLocation(shadowProg, "uLightVP"),
    scVP:      gl.getUniformLocation(sceneProg, "uViewProj"),
    scLightVP: gl.getUniformLocation(sceneProg, "uLightVP"),
    scShadow:  gl.getUniformLocation(sceneProg, "uShadowMap"),
    scCam:     gl.getUniformLocation(sceneProg, "uCamPos"),
    scLight:   gl.getUniformLocation(sceneProg, "uLightDir"),
    postTex:   gl.getUniformLocation(postProg, "uSceneTex"),
  };

  function renderAt(timeSec) {
    wasm.build_frame(timeSec, canvas.width / canvas.height);

    const vCount = wasm.get_vert_count();
    const iCount = wasm.get_index_count();
    const opaqueCount = wasm.get_opaque_index_count();
    const transOffset = wasm.get_trans_index_offset();
    const transCount  = wasm.get_trans_index_count();

    const mem = wasm.memory.buffer;
    const verts = new Float32Array(mem, wasm.get_vert_ptr(), vCount * 12);
    const idxs  = new Uint32Array(mem, wasm.get_index_ptr(), iCount);
    const cam   = new Float32Array(mem, wasm.get_camera_ptr(), 40);

    const viewProj = cam.subarray(0, 16);
    const lightVP  = cam.subarray(16, 32);

    gl.bindVertexArray(meshVao);
    gl.bindBuffer(gl.ARRAY_BUFFER, vbo);
    gl.bufferData(gl.ARRAY_BUFFER, verts, gl.DYNAMIC_DRAW);
    gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, ibo);
    gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, idxs, gl.DYNAMIC_DRAW);

    // --- PASS 1: Shadow Map ---
    gl.bindFramebuffer(gl.FRAMEBUFFER, shadowFbo);
    gl.viewport(0, 0, shadowSize, shadowSize);
    gl.enable(gl.DEPTH_TEST);
    gl.depthMask(true);
    gl.disable(gl.BLEND);
    gl.enable(gl.CULL_FACE);
    gl.cullFace(gl.BACK);
    gl.clear(gl.DEPTH_BUFFER_BIT);
    gl.useProgram(shadowProg);
    gl.uniformMatrix4fv(loc.shLightVP, false, lightVP);
    gl.drawElements(gl.TRIANGLES, opaqueCount, gl.UNSIGNED_INT, 0);

    // --- PASS 2: Main Scene (Backdrop + Opaque + Transparent Cornea) ---
    gl.bindFramebuffer(gl.FRAMEBUFFER, sceneFbo);
    gl.viewport(0, 0, canvas.width, canvas.height);
    gl.clear(gl.DEPTH_BUFFER_BIT);

    // Backdrop full-screen triangle
    gl.disable(gl.DEPTH_TEST);
    gl.depthMask(false);
    gl.disable(gl.CULL_FACE);
    gl.useProgram(bgProg);
    gl.bindVertexArray(emptyVao);
    gl.drawArrays(gl.TRIANGLES, 0, 3);

    // 3D Meshes
    gl.enable(gl.DEPTH_TEST);
    gl.depthMask(true);
    gl.enable(gl.CULL_FACE);
    gl.cullFace(gl.BACK);
    gl.useProgram(sceneProg);
    gl.bindVertexArray(meshVao);
    gl.uniformMatrix4fv(loc.scVP, false, viewProj);
    gl.uniformMatrix4fv(loc.scLightVP, false, lightVP);
    gl.uniform3f(loc.scCam, cam[32], cam[33], cam[34]);
    gl.uniform3f(loc.scLight, cam[36], cam[37], cam[38]);
    gl.activeTexture(gl.TEXTURE0);
    gl.bindTexture(gl.TEXTURE_2D, shadowTex);
    gl.uniform1i(loc.scShadow, 0);

    // Opaque pass
    gl.drawElements(gl.TRIANGLES, opaqueCount, gl.UNSIGNED_INT, 0);

    // Transparent cornea catchlight pass
    gl.enable(gl.BLEND);
    gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
    gl.depthMask(false);
    gl.drawElements(gl.TRIANGLES, transCount, gl.UNSIGNED_INT, transOffset * 4);
    gl.depthMask(true);
    gl.disable(gl.BLEND);

    // --- PASS 3: Filmic Post-Process to Canvas ---
    gl.bindFramebuffer(gl.FRAMEBUFFER, null);
    gl.viewport(0, 0, canvas.width, canvas.height);
    gl.disable(gl.DEPTH_TEST);
    gl.disable(gl.CULL_FACE);
    gl.useProgram(postProg);
    gl.bindVertexArray(emptyVao);
    gl.activeTexture(gl.TEXTURE0);
    gl.bindTexture(gl.TEXTURE_2D, sceneTex);
    gl.uniform1i(loc.postTex, 0);
    gl.drawArrays(gl.TRIANGLES, 0, 3);

    gl.finish();
    return {
      glError: gl.getError(),
      time: timeSec,
      verts: vCount,
      tris: Math.floor(iCount / 3),
    };
  }

  return { renderAt };
}

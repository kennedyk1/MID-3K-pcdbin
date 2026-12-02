"use strict";

function parseCalibration(text) {
  const lines = text.split(/\r?\n/).map(line => line.replace(/#.*$/, "").trim()).filter(Boolean);
  const field = key => lines.find(line => line.startsWith(`${key}:`))?.slice(key.length + 1).trim();
  function matrix(key, size) {
    const start = lines.indexOf(`${key}:`) + 1;
    if (!start) throw new Error(`Missing calibration matrix ${key}.`);
    const rows = lines.slice(start, start + size).map(line => JSON.parse(line.replace(/^-\s+/, "")));
    if (rows.length !== size || !rows.every(row => row.length === size && row.every(Number.isFinite))) {
      throw new Error(`Invalid calibration matrix ${key}.`);
    }
    return rows;
  }

  const [width, height] = JSON.parse(field("image_size_px"));
  const K = matrix("K", 3);
  const D = JSON.parse(field("D"));
  const transform = matrix("T_color_from_lidar", 4);
  if (![width, height].every(value => Number.isInteger(value) && value > 0) ||
      field("camera_model") !== "pinhole" || field("distortion_model") !== "opencv_radial_tangential" ||
      field("translation_unit") !== "m" || D.length !== 5 || !D.every(Number.isFinite) ||
      K[0][0] <= 0 || K[1][1] <= 0 || transform[3].some((value, i) => value !== Number(i === 3))) {
    throw new Error("Unsupported camera or LiDAR calibration.");
  }
  return { width, height, K, D, transform };
}

function readPointCloud2(buffer) {
  const data = new DataView(buffer);
  let offset = 0;

  function requireBytes(length) {
    if (!Number.isSafeInteger(length) || length < 0 || offset + length > data.byteLength) {
      throw new Error("Truncated PointCloud2 message.");
    }
  }

  function uint8() {
    requireBytes(1);
    return data.getUint8(offset++);
  }

  function uint32() {
    requireBytes(4);
    const value = data.getUint32(offset, true);
    offset += 4;
    return value;
  }

  function text() {
    const length = uint32();
    requireBytes(length);
    const value = new TextDecoder().decode(new Uint8Array(buffer, offset, length));
    offset += length;
    return value;
  }

  function header() {
    uint32();
    uint32();
    uint32();
    text();
  }

  header();
  const height = uint32();
  const width = uint32();
  const fieldCount = uint32();
  if (!height || !width || fieldCount > 64) throw new Error("Invalid PointCloud2 dimensions or fields.");

  const fields = [];
  for (let i = 0; i < fieldCount; i++) {
    fields.push({ name: text(), offset: uint32(), datatype: uint8(), count: uint32() });
  }
  const isBigEndian = uint8();
  const pointStep = uint32();
  const rowStep = uint32();
  const payloadLength = uint32();
  const payloadOffset = offset;
  requireBytes(payloadLength);
  offset += payloadLength;
  uint8();
  if (offset !== data.byteLength) throw new Error("Unexpected trailing PointCloud2 data.");
  if (isBigEndian) throw new Error("Big-endian PointCloud2 messages are not supported.");
  if (rowStep < width * pointStep || payloadLength !== height * rowStep) {
    throw new Error("Invalid PointCloud2 point layout.");
  }

  const fieldTypes = { x: 7, y: 7, z: 7, intensity: 7, reflectivity: 4, ambient: 4 };
  const fieldOffsets = {};
  for (const [name, datatype] of Object.entries(fieldTypes)) {
    const field = fields.find(candidate => candidate.name === name);
    const size = datatype === 7 ? 4 : 2;
    if (!field || field.datatype !== datatype || field.count !== 1 || field.offset + size > pointStep) {
      throw new Error(`Expected ${name} in the PointCloud2 fields.`);
    }
    fieldOffsets[name] = field.offset;
  }

  return {
    height,
    width,
    pointStep,
    rowStep,
    payloadOffset,
    fieldOffsets,
    data,
  };
}

function distort(x, y, [k1, k2, p1, p2, k3]) {
  const xx = x * x;
  const yy = y * y;
  const xy = x * y;
  const r2 = xx + yy;
  return [1 + r2 * (k1 + r2 * (k2 + r2 * k3)), 2 * p1 * xy + p2 * (r2 + 2 * xx), p1 * (r2 + 2 * yy) + 2 * p2 * xy];
}

function agreesWithInverseLens(dx, dy, x, y, D) {
  let rx = dx;
  let ry = dy;
  // The same inverse-distortion check used by the Python projection rejects folded rays.
  for (let i = 0; i < 50; i++) {
    const [radial, tx, ty] = distort(rx, ry, D);
    if (!(radial > 0)) return false;
    const nextX = (dx - tx) / radial;
    const nextY = (dy - ty) / radial;
    const converged = Math.abs(nextX - rx) < 1e-13 && Math.abs(nextY - ry) < 1e-13;
    rx = nextX;
    ry = nextY;
    if (converged) break;
  }
  return Math.abs(rx - x) <= 1e-5 && Math.abs(ry - y) <= 1e-5;
}

const modalityNames = ["range", "intensity", "reflectivity", "ambient"];
const modalities = new Set(modalityNames);

function assertModality(modality) {
  if (!modalities.has(modality)) {
    throw new Error("Unsupported LiDAR modality.");
  }
}

function valueFor(point, modality) {
  return point[modality];
}

function sparseFor(frame, modality) {
  assertModality(modality);
  const sparse = new Float32Array(frame.width * frame.height).fill(NaN);
  let previousPixel = -1;
  for (const point of frame.projected) {
    if (point.pixel === previousPixel) continue;
    previousPixel = point.pixel;
    const value = valueFor(point, modality);
    if (Number.isFinite(value)) sparse[point.pixel] = value;
  }
  return sparse;
}

function sparseMaps(frame) {
  return Object.fromEntries(modalityNames.map(modality => [modality, sparseFor(frame, modality)]));
}

function prepareFrame(cloud, calibration) {
  const pointCloud = readPointCloud2(cloud);
  const { height: cloudHeight, width: cloudWidth, pointStep, rowStep, payloadOffset,
    fieldOffsets: { x: ix, y: iy, z: iz, intensity: ii, reflectivity: ir, ambient: ia }, data } = pointCloud;
  const { width, height, K, D, transform: [a, b, c] } = calibration;
  const [fx, , cx] = K[0];
  const [, fy, cy] = K[1];
  const hasDistortion = D.some(value => value !== 0);
  const projected = [];
  for (let row = 0; row < cloudHeight; row++) {
    const rowOffset = payloadOffset + row * rowStep;
    for (let column = 0; column < cloudWidth; column++) {
      const offset = rowOffset + column * pointStep;
      const x = data.getFloat32(offset + ix, true);
      const y = data.getFloat32(offset + iy, true);
      const z = data.getFloat32(offset + iz, true);
      const range = Math.hypot(x, y, z);
      if (!Number.isFinite(range) || range <= 0) continue;
      const intensity = data.getFloat32(offset + ii, true);
      const reflectivity = data.getUint16(offset + ir, true);
      const ambient = data.getUint16(offset + ia, true);
      if (!Number.isFinite(intensity)) continue;
      const depth = c[0] * x + c[1] * y + c[2] * z + c[3];
      if (depth <= 0) continue;
      const nx = (a[0] * x + a[1] * y + a[2] * z + a[3]) / depth;
      const ny = (b[0] * x + b[1] * y + b[2] * z + b[3]) / depth;
      const [radial, tx, ty] = distort(nx, ny, D);
      const dx = nx * radial + tx;
      const dy = ny * radial + ty;
      const u = fx * dx + cx;
      const v = fy * dy + cy;
      if (!(u >= -0.5 && u < width - 0.5 && v >= -0.5 && v < height - 0.5)) continue;
      if (hasDistortion && !agreesWithInverseLens(dx, dy, nx, ny, D)) continue;
      const pixel = Math.floor(v + 0.5) * width + Math.floor(u + 0.5);
      projected.push({ u, v, depth, pixel, range: Math.fround(range), intensity: Math.fround(intensity), reflectivity, ambient });
    }
  }

  projected.sort((first, second) => first.pixel - second.pixel || first.depth - second.depth);
  const offsets = new Uint32Array(width * height + 1);
  for (const point of projected) {
    offsets[point.pixel + 1]++;
  }
  for (let i = 1; i < offsets.length; i++) offsets[i] += offsets[i - 1];
  const frame = { width, height, projected, offsets };
  frame.rangeSparse = sparseFor(frame, "range");
  return frame;
}

function selectCluster(neighbours, jumpThreshold, minClusterPoints, ratioThreshold) {
  let start = 0;
  let foregroundEnd = 0;
  let foregroundStart = 0;
  let backgroundSize = 0;
  let backgroundStart = 0;
  for (let end = 1; end <= neighbours.length; end++) {
    if (end < neighbours.length) {
      const previous = neighbours[end - 1].range;
      const current = neighbours[end].range;
      if ((current - previous) / (current + previous) <= jumpThreshold) continue;
    }
    const size = end - start;
    if (size >= minClusterPoints) {
      if (!foregroundEnd) {
        foregroundStart = start;
        foregroundEnd = end;
      } else if (size > backgroundSize) {
        backgroundStart = start;
        backgroundSize = size;
      }
    }
    start = end;
  }
  if (!backgroundSize) return [0, neighbours.length];
  return (foregroundEnd - foregroundStart) / backgroundSize >= ratioThreshold
    ? [foregroundStart, foregroundEnd]
    : [backgroundStart, backgroundStart + backgroundSize];
}

function densify(frame, { windowSize, jumpThreshold, minClusterPoints, ratioThreshold }) {
  const { width, height, projected, offsets, rangeSparse } = frame;
  const radius = Math.floor(windowSize / 2);
  const dense = Object.fromEntries(modalityNames.map(modality => [modality, new Float32Array(rangeSparse.length).fill(NaN)]));
  const neighbours = [];
  const byRange = (first, second) => first.range - second.range;
  for (let y = 0; y < height; y++) {
    const top = Math.max(0, y - radius);
    const bottom = Math.min(height, y + radius + 1);
    for (let x = 0; x < width; x++) {
      const left = Math.max(0, x - radius);
      const right = Math.min(width, x + radius + 1);
      neighbours.length = 0;
      for (let row = top; row < bottom; row++) {
        const start = offsets[row * width + left];
        const end = offsets[row * width + right];
        for (let n = start; n < end; n++) neighbours.push(projected[n]);
      }
      if (!neighbours.length) continue;
      neighbours.sort(byRange);
      const [start, end] = selectCluster(neighbours, jumpThreshold, minClusterPoints, ratioThreshold);
      const pixel = y * width + x;
      const reference = Number.isNaN(rangeSparse[pixel]) ? neighbours[0].range : rangeSparse[pixel];
      let rangeSum = 0;
      let intensitySum = 0;
      let reflectivitySum = 0;
      let ambientSum = 0;
      let weights = 0;
      for (let n = start; n < end; n++) {
        const point = neighbours[n];
        const dx = x - point.u;
        const dy = y - point.v;
        const spatialWeight = 1 / (1 + Math.sqrt(dx * dx + dy * dy));
        const rangeWeight = 1 / (1 + Math.abs(reference - point.range));
        const weight = spatialWeight * rangeWeight;
        rangeSum += point.range * weight;
        intensitySum += point.intensity * weight;
        reflectivitySum += point.reflectivity * weight;
        ambientSum += point.ambient * weight;
        weights += weight;
      }
      if (weights > 0) {
        dense.range[pixel] = rangeSum / weights;
        dense.intensity[pixel] = intensitySum / weights;
        dense.reflectivity[pixel] = reflectivitySum / weights;
        dense.ambient[pixel] = ambientSum / weights;
      }
    }
  }
  return dense;
}

let frame;
self.onmessage = ({ data }) => {
  try {
    const start = performance.now();
    if (data.type === "prepare") {
      frame = prepareFrame(data.cloud, parseCalibration(data.calibration));
      const sparse = sparseMaps(frame);
      self.postMessage({ type: "sparse", width: frame.width, height: frame.height, count: frame.projected.length, sparse }, modalityNames.map(modality => sparse[modality].buffer));
    } else if (data.type === "densify" && frame) {
      const dense = densify(frame, data.settings);
      self.postMessage({ type: "dense", revision: data.revision, elapsed: performance.now() - start, dense }, modalityNames.map(modality => dense[modality].buffer));
    }
  } catch (error) {
    self.postMessage({ type: "error", message: error.message });
  }
};

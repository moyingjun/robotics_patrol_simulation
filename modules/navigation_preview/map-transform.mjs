const rotate = ([x, y], angle) => [Math.cos(angle)*x-Math.sin(angle)*y, Math.sin(angle)*x+Math.cos(angle)*y];

export function gridToMap(grid, meta) {
  const [x,y]=rotate(grid.map(n=>n*meta.resolution),meta.origin[2]);
  return [x+meta.origin[0],y+meta.origin[1]];
}

export function mapToGrid(point, meta) {
  return rotate([point[0]-meta.origin[0],point[1]-meta.origin[1]],-meta.origin[2]).map(n=>n/meta.resolution);
}

export function mapToScreen(point, meta, view) {
  const [gx,gy]=mapToGrid(point,meta);
  return [view.x+gx*view.scale,view.y+(meta.height-gy)*view.scale];
}

export function screenToGrid(point, meta, view) {
  return [(point[0]-view.x)/view.scale,meta.height-(point[1]-view.y)/view.scale];
}

export function screenToMap(point, meta, view) {
  return gridToMap(screenToGrid(point,meta,view),meta);
}

export function screenCell(point, meta, view) {
  const gx=(point[0]-view.x)/view.scale, row=(point[1]-view.y)/view.scale;
  if (!Number.isFinite(gx) || !Number.isFinite(row) || gx<0 || row<0 || gx>=meta.width || row>=meta.height) return null;
  return [Math.floor(gx),meta.height-1-Math.floor(row)];
}

export function zoomAt(view, screen, scale) {
  const ratio=scale/view.scale;
  return {x:screen[0]-(screen[0]-view.x)*ratio,y:screen[1]-(screen[1]-view.y)*ratio,scale};
}

export function worldToMap(point, datum) {
  const [x,y]=rotate(point,datum[2]);
  return [x+datum[0],y+datum[1]];
}

export function mapToWorld(point, datum) {
  return rotate([point[0]-datum[0],point[1]-datum[1]],-datum[2]);
}

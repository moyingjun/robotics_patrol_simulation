import {test} from 'node:test';
import assert from 'node:assert/strict';
import * as geo from './map-transform.mjs';

const map={origin:[-1.436,-3.05,0],width:162,height:122,resolution:.05};
const view={x:31,y:74,scale:4};
function equal(actual,expected) {
  assert.equal(actual.length,expected.length);
  actual.forEach((value,index)=>assert.ok(Math.abs(value-expected[index])<1e-9,JSON.stringify({actual,expected})));
}

test('the actual warehouse PGM top-left refers to the highest map row',()=>{
  equal(geo.screenToMap([33,76],map,view),[-1.411,3.025]);
  equal(geo.screenToMap([33,560],map,view),[-1.411,-3.025]);
  assert.deepEqual(geo.screenCell([33,76],map,view),[0,121]);
  assert.deepEqual(geo.screenCell([33,560],map,view),[0,0]);
});
test('origin yaw rotates both coordinates and target heading',()=>{
  const rotated={...map,origin:[3,-1,Math.PI/2],resolution:.5};
  equal(geo.gridToMap([2,3],rotated),[1.5,0]);
  const arr=geo.screenToMap([31+2*4,74+(122-3)*4],rotated,view);
  equal(arr,[1.5,0]);
  equal(geo.mapToGrid(arr,rotated),[2,3]);
});
test('zoom anchor and pan recover the same world point',()=>{
  const meta={...map,origin:[-2,7,.631]};
  const screen=[100,240], point=geo.screenToMap(screen,meta,view);
  const zoom=geo.zoomAt(view,screen,7.3);
  equal(geo.mapToScreen(point,meta,zoom),screen);
  const dragged={...zoom,x:zoom.x-37,y:zoom.y+18};
  equal(geo.screenToMap([63,258],meta,dragged),point);
  // DOM pointer coordinates are CSS pixels at either backing resolution.
  for(const dpr of [1,2]) equal(geo.screenToMap(screen.map(n=>n*dpr/dpr),meta,zoom),point);
});
test('reject padding, right and bottom borders, and non-finite inputs',()=>{
  for(const pt of [[30,74],[31,73],[679,74],[31,562],[NaN,90]]) assert.equal(geo.screenCell(pt,map,view),null);
  assert.deepEqual(geo.screenCell([31,74],map,view),[0,121]);
});
test('scene origin agrees with registered world home and raster grid',()=>{
  equal(geo.worldToMap([-2.60,0],[2.60,0,0]),[0,0]);
  equal(geo.mapToWorld([0,0],[2.60,0,0]),[-2.60,0]);
  const world=[1,-.4], datum=[2.6,.7,-.75];
  equal(geo.mapToWorld(geo.worldToMap(world,datum),datum),world);
});

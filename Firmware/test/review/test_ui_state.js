const fs=require('fs'),vm=require('vm'),assert=require('assert'),cp=require('child_process');
const source=process.env.KH_REVIEW_BASELINE?cp.execFileSync('git',['show','dca70a0:Firmware/data/www/app.js'],{encoding:'utf8'}):fs.readFileSync(require('path').join(__dirname,'../../data/www/app.js'),'utf8');
function extract(name){const start=source.indexOf('function '+name+'(');let p=source.indexOf('{',start),depth=1;for(++p;depth;++p){if(source[p]==='{')++depth;if(source[p]==='}')--depth;}return source.slice(start,p);}
const el={innerHTML:''};const sandbox={document:{getElementById:()=>el},_alertState:{},location:{host:'aquarium.example:8443',hostname:'aquarium.example',protocol:'https:'},WebSocket:class{constructor(url){sandbox.socketURL=url;}},handleMessage(){}};
vm.createContext(sandbox);vm.runInContext(extract('updateAlerts'),sandbox);
sandbox.updateAlerts({measurement_failed:true,measurementStale:true,storage_fault:true,phSensorReady:false});
assert.match(el.innerHTML,/Latest KH test failed/);assert.match(el.innerHTML,/stale/);assert.match(el.innerHTML,/Storage fault/);assert.match(el.innerHTML,/sensor unavailable/);
sandbox.updateAlerts({hclVol:500});assert.match(el.innerHTML,/Latest KH test failed/,'partial state must preserve active alerts');
sandbox.updateAlerts({measurement_failed:false,measurementStale:false,storage_fault:false,phSensorReady:true});assert(!/Latest KH test failed|Storage fault|sensor unavailable/.test(el.innerHTML));
vm.runInContext(extract('connect'),sandbox);sandbox.connect();assert.equal(sandbox.socketURL,'wss://aquarium.example:8443/ws');
console.log('PASS overview health, partial state, recovery, proxy WebSocket URL');

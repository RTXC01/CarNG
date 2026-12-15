-- Run twice via run_lua_vehicle on the stationary TT2. Axes are world-relative.
local m=0
local n=0
local b=0
local t=0
local groups={}
for _,p in pairs(v.data.nodes) do n=n+1
local w=obj:getNodeMass(p.cid) m=m+w
local k=p.partOrigin or "other" groups[k]=(groups[k] or 0)+w end
for _,p in pairs(v.data.beams) do b=b+1 end
for _,p in pairs(v.data.triangles) do t=t+1 end
local hubs={}
for _,w in pairs(wheels.wheels) do
local p=obj:getNodePosition(w.node1)
local q=obj:getNodePosition(w.node2)
local c=(p+q)*0.5 hubs[w.name]={c.x,c.y,c.z,w.radius,w.tireWidth}
end
return jsonEncode({nodes=n,beams=b,triangles=t,mass=m,groups=groups,hubs=hubs})

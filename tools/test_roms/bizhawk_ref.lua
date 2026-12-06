-- Reference dump driver for tools/test_roms/bizhawk_ref.sh (BizHawk's Lua). Environment: REF_LIST (lines: id<TAB>rom<TAB>
-- frames (comma list)<TAB>input script or "-"), REF_OUT (root: ROM id/ wram_N.bin, aram_N.bin, frame_N.png ...).
local root = os.getenv("REF_OUT")
local names = {UP="Up",DOWN="Down",LEFT="Left",RIGHT="Right",SELECT="Select",START="Start",Y="Y",B="B",X="X",A="A",L="L",R="R"}
local function has_domain(name) for _, d in ipairs(memory.getmemorydomainlist()) do if d == name then return true end end return false end
local function dump(domain, size, path)
  local f = io.open(path, "wb")
  for base = 0, size - 1, 4096 do
    local bytes = memory.read_bytes_as_array(base, math.min(4096, size - base), domain)
    local parts = {}
    for i = 1, #bytes do parts[i] = string.char(bytes[i]) end
    f:write(table.concat(parts))
  end
  f:close()
end
local function run_one(id, rom, frames, sp)
  local out = root .. "/" .. id .. ".partial"
  os.execute('rm -rf "' .. out .. '"; mkdir -p "' .. out .. '"')
  client.openrom(rom)
  local tries = 0
  while emu.getsystemid() == "NULL" and tries < 600 do emu.yield(); tries = tries + 1 end
  if emu.getsystemid() == "NULL" then local f = io.open(out .. "/FAILED_LOAD", "w"); f:close(); return end
  local want, last = {}, 0
  for n in string.gmatch(frames, "%d+") do want[tonumber(n)] = true; if tonumber(n) > last then last = tonumber(n) end end
  local script = {}
  if sp ~= "-" then
    for line in io.lines(sp) do
      local fr, b = line:match("^%s*(%d+)%s+(%S+)")
      if fr then
        local pad = {}
        if b ~= "-" then for x in b:gmatch("[^+]+") do pad["P1 " .. names[x:upper()]] = true end end
        script[#script + 1] = {tonumber(fr), pad}
      end
    end
  end
  local si, pad, f = 0, {}, 0
  while true do
    while si < #script and script[si + 1][1] <= f + 1 do si = si + 1; pad = script[si][2] end
    joypad.set(pad)
    emu.frameadvance()
    f = f + 1
    if want[f] then
      local t = string.format("%s/%%s_%06d.%%s", out, f)
      dump("WRAM", 0x20000, string.format(t, "wram", "bin"))
      if has_domain("APURAM") then dump("APURAM", 0x10000, string.format(t, "aram", "bin")) end
      -- Cartridge RAM: the core has no domain for it, so read $70:0000.. (32 KiB, the test ROMs' size) off the system bus.
      if has_domain("System Bus") then
        local sf = io.open(string.format(t, "sram", "bin"), "wb")
        for base = 0, 0x7FFF, 4096 do
          local bytes = memory.read_bytes_as_array(0x700000 + base, 4096, "System Bus")
          local parts = {}
          for i = 1, #bytes do parts[i] = string.char(bytes[i]) end
          sf:write(table.concat(parts))
        end
        sf:close()
      end
      if has_domain("SA1 IRAM") then dump("SA1 IRAM", 0x800, string.format(t, "iram", "bin")) end
      for _, d in ipairs({{"VRAM", "vram"}, {"CGRAM", "cgram"}, {"OAM", "oam"}}) do
        if has_domain(d[1]) then dump(d[1], memory.getmemorydomainsize(d[1]), string.format(t, d[2], "bin")) end
      end
      client.screenshot(string.format(t, "frame", "png"))
    end
    if f >= last then break end
  end
  os.execute('rm -rf "' .. root .. '/' .. id .. '"; mv "' .. out .. '" "' .. root .. '/' .. id .. '"')
end
client.speedmode(6400)
client.frameskip(0)
for line in io.lines(os.getenv("REF_LIST")) do
  local id, rom, frames, sp = line:match("^([^\t]+)\t([^\t]+)\t([^\t]+)\t([^\t]+)")
  if id then
    local ok, err = pcall(run_one, id, rom, frames, sp)
    if not ok then local f = io.open(root .. "/" .. id .. ".LUA_ERROR", "w"); f:write(tostring(err)); f:close() end
  end
end
client.exit()

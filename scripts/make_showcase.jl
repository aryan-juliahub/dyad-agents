# Showcase figures and animation from scenarios/lisbon/showcase.jl output.
#
#   julia +1.13.2 --project=scripts -e 'using Pkg; Pkg.instantiate()'
#   julia +1.13.2 --project=scripts scripts/make_showcase.jl [figure names...]
#
# Names: anim hero congestion modes metro waste emergency equilibrium
# (default: all). Reads scenarios/lisbon/output/showcase/, writes assets/.
# Uses the Inter font if INTER_DIR (or ../dyad-city/assets/raw/fonts/...)
# holds its TTFs.

using CairoMakie, CSV, DataFrames, ColorSchemes, JSON, Printf, Statistics
using DyadAgents: read_positions, FAMILIES

const ROOT = normpath(joinpath(@__DIR__, ".."))
const RUN = get(ENV, "SHOWCASE_RUN", joinpath(ROOT, "scenarios", "lisbon", "output", "showcase"))
const NETDIR = joinpath(ROOT, "scenarios", "lisbon", "network")
const OUT = joinpath(ROOT, "assets")
mkpath(OUT)
const SAMPLE = 0.1
const WANT = isempty(ARGS) ? ["anim", "hero", "congestion", "modes", "metro", "waste", "emergency", "equilibrium"] : ARGS

# --- style (dyad-city palette) ------------------------------------------------------
const INK, INK2, PAPER, GRID = colorant"#1D2433", colorant"#5B6475", colorant"#F7F5F0", colorant"#E4DFD6"
const BG, GLOW = colorant"#0A0F1E", colorant"#5CE1E6"
const METRO = Dict("Azul" => colorant"#4E84C4", "Amarela" => colorant"#F9B800", "Verde" => colorant"#00A88F",
                   "Vermelha" => colorant"#E4003A")
const METRO_ORDER = ["Azul", "Amarela", "Verde", "Vermelha"]
const C_CAR, C_TAXI, C_BUS = colorant"#D6E4FF", colorant"#FFD23F", colorant"#C792EA"
const C_FREIGHT, C_TRUCK, C_AMB, C_FIRE = colorant"#FF9F43", colorant"#7CFC9A", colorant"#FFFFFF", colorant"#FF3B30"
const C_ON, C_OFF = colorant"#257DE0", colorant"#F47230"
const ATTRIB = "Map data © OpenStreetMap contributors (ODbL)"
fam(s) = UInt8(findfirst(==(s), FAMILIES))

fontdir = get(ENV, "INTER_DIR") do
    cands = [joinpath(ROOT, up..., "dyad-city", "assets", "raw", "fonts", "inter", "extras", "ttf") for up in (("..",), ("..", ".."))]
    something(findfirst(d -> isfile(joinpath(d, "Inter-Regular.ttf")), cands) |> i -> i === nothing ? nothing : cands[i], "")
end
const FONTS = isfile(joinpath(fontdir, "Inter-Regular.ttf")) ?
    (; regular = joinpath(fontdir, "Inter-Regular.ttf"), bold = joinpath(fontdir, "Inter-SemiBold.ttf"),
       display = joinpath(fontdir, "InterDisplay-Bold.ttf"), light = joinpath(fontdir, "InterDisplay-Light.ttf")) :
    (; regular = "TeX Gyre Heros Makie", bold = "TeX Gyre Heros Makie Bold", display = "TeX Gyre Heros Makie Bold",
       light = "TeX Gyre Heros Makie")

light_theme() = set_theme!(Theme(
    fonts = FONTS, fontsize = 15, textcolor = INK, backgroundcolor = PAPER,
    Axis = (backgroundcolor = PAPER, xgridcolor = GRID, ygridcolor = GRID, leftspinevisible = false,
            rightspinevisible = false, topspinevisible = false, bottomspinecolor = INK2, xtickcolor = INK2,
            ytickcolor = INK2, xticklabelcolor = INK2, yticklabelcolor = INK2, titlealign = :left, titlefont = :bold,
            titlesize = 16, ylabelcolor = INK2, xlabelcolor = INK2),
    Legend = (framevisible = false, backgroundcolor = PAPER, labelcolor = INK)))

title!(fig, t, sub) = (Label(fig[-1, :], t; fontsize = 22, font = :bold, halign = :left, tellwidth = false);
    Label(fig[0, :], sub; fontsize = 14, color = INK2, halign = :left, tellwidth = false, justification = :left,
          padding = (0, 0, 8, 0)))
credit!(fig, row, s) = Label(fig[row, :], s; fontsize = 11, color = INK2, halign = :right, tellwidth = false)
save_fig(fig, name) = (save(joinpath(OUT, name * ".png"), fig; px_per_unit = 2); println("wrote ", name))
hhmm(t) = @sprintf("%02d:%02d", mod(floor(Int, t / 3600), 24), floor(Int, mod(t, 3600) / 60))
thousands(x) = replace(string(round(Int, x)), r"(?<=\d)(?=(\d{3})+$)" => ",")

# --- network geometry ---------------------------------------------------------------
const NODES = CSV.read(joinpath(NETDIR, "nodes.csv.gz"), DataFrame; types = Dict(:id => String, :parish => String))
const LINKS = CSV.read(joinpath(NETDIR, "links.csv.gz"), DataFrame;
                       types = Dict(:id => String, :from => String, :to => String, :highway => String, :ref => String,
                                    :modes => String, :crosses_boundary => String, :name => String))
const NXY = Dict(r.id => Point2f(r.x, r.y) for r in eachrow(NODES))
const LIDX = Dict(id => i for (i, id) in enumerate(LINKS.id))
seg(i) = (NXY[LINKS.from[i]], NXY[LINKS.to[i]])
const ROAD = [i for i in 1:nrow(LINKS) if occursin("car", coalesce(LINKS.modes[i], ""))]
const RAIL = [i for i in 1:nrow(LINKS) if coalesce(LINKS.modes[i], "") == "rail"]
const MAJOR = Set(["motorway", "motorway_link", "trunk", "trunk_link", "primary", "primary_link", "secondary",
                   "secondary_link"])

# Affine lon/lat → EPSG:3763 fitted on the nodes, for the boundary GeoJSON.
const LL2XY = let A = hcat(NODES.lon, NODES.lat, ones(nrow(NODES)))
    (A \ NODES.x, A \ NODES.y)
end
ll2xy(lon, lat) = Point2f(LL2XY[1][1] * lon + LL2XY[1][2] * lat + LL2XY[1][3],
                          LL2XY[2][1] * lon + LL2XY[2][2] * lat + LL2XY[2][3])
const BOUNDARY = let g = JSON.parsefile(joinpath(ROOT, "scenarios", "lisbon", "build", "geo", "lisbon_municipality.geojson"))
    ring = g["features"][1]["geometry"]["coordinates"][1]
    [ll2xy(c[1], c[2]) for c in ring]
end
const XLIM = extrema(p[1] for p in BOUNDARY) .+ (-400, 400)
const YLIM = extrema(p[2] for p in BOUNDARY) .+ (-400, 400)

function map_axis(pos; bg = BG)
    ax = Axis(pos; aspect = DataAspect(), backgroundcolor = bg, limits = (XLIM..., YLIM...))
    hidedecorations!(ax)
    hidespines!(ax)
    return ax
end

function glow_lines!(ax, segs, color; width = 1.0, layers = 4, halo = 0.05, alpha = 0.9, step = 2.0)
    for k in layers:-1:1
        linesegments!(ax, segs; color = (color, halo), linewidth = width + k * step)
    end
    linesegments!(ax, segs; color = (color, alpha), linewidth = width)
end

function dark_base!(ax; road_alpha = 0.10)
    poly!(ax, BOUNDARY; color = colorant"#0E1A33", strokewidth = 0)
    segs = [p for i in ROAD for p in seg(i)]
    linesegments!(ax, segs; color = (GLOW, road_alpha), linewidth = 0.35)
    glow_lines!(ax, BOUNDARY_SEGS, GLOW; width = 1.2, layers = 4, halo = 0.05, alpha = 0.7)
    for line in METRO_ORDER
        s = [p for i in RAIL if coalesce(LINKS.ref[i], "") == line for p in seg(i)]
        glow_lines!(ax, s, METRO[line]; width = 1.8, layers = 4, halo = 0.08, alpha = 0.85, step = 1.6)
    end
end
const BOUNDARY_SEGS = [p for k in 1:length(BOUNDARY)-1 for p in (BOUNDARY[k], BOUNDARY[k+1])]

# --- simulation output --------------------------------------------------------------
loadrun(name) = CSV.read(joinpath(RUN, name), DataFrame)

function speed_table()
    df = CSV.read(joinpath(RUN, "links_speed.csv.gz"), DataFrame; types = Dict(:link => String))
    rcols = [c for c in names(df) if startswith(c, "r")]
    vcols = [c for c in names(df) if startswith(c, "v")]
    bins = [parse(Int, c[2:end]) for c in rcols]
    idx = [LIDX[l] for l in df.link]
    return (idx = idx, ratio = Matrix{Float32}(df[:, rcols]) ./ 100, vol = Matrix{Int}(df[:, vcols]),
            t = bins .* 900.0 .+ 450.0)
end

# Congestion colour: free flow is a faint glow, slow links run amber to red.
const CONG = cgrad([colorant"#FF2D55", colorant"#FF7A1A", colorant"#FFC93C", colorant"#5CE1E6"], [0.0, 0.35, 0.6, 1.0])
function cong_color(r, v)
    c = CONG[clamp((r - 0.15) / 0.75, 0, 1)]
    a = r >= 0.85 ? 0.12 : 0.35 + 0.6 * (0.85 - r) / 0.85
    return RGBAf(c.r, c.g, c.b, v > 0 ? a : 0.0)
end

struct Positions
    P::NamedTuple
    times::Vector{Float64}
    ranges::Vector{UnitRange{Int}}
end
function load_positions()
    P = read_positions(joinpath(RUN, "positions.bin.gz"))
    times, ranges = Float64[], UnitRange{Int}[]
    i = 1
    while i <= length(P.t)
        j = searchsortedlast(P.t, P.t[i])
        push!(times, P.t[i])
        push!(ranges, i:j)
        i = j + 1
    end
    return Positions(P, times, ranges)
end
sample_at(pos::Positions, t) = pos.ranges[argmin(abs.(pos.times .- t))]

function bins_table()
    df = CSV.read(joinpath(RUN, "bins_fill.csv.gz"), DataFrame; types = Dict(:bin => String))
    tc = [c for c in names(df) if startswith(c, "t")]
    return (xy = Point2f.(df.x, df.y), t = [parse(Float64, c[2:end]) for c in tc], fill = Matrix{UInt8}(df[:, tc]))
end

# --- the animation frame --------------------------------------------------------------

const BIN_CMAP = cgrad([colorant"#1B4D5C", colorant"#2FA4A9", colorant"#F9B800", colorant"#FF2D55"], [0.0, 0.5, 0.8, 1.0])

struct Scene_
    fig::Figure
    update!::Function
end

# A figure with the map and its live layers; `update!(t, k)` redraws for sim time t, frame number k.
function city_scene(; size = (960, 600), pos, sp, bins, tv, layout = :anim, title = true)
    fig = Figure(; size, backgroundcolor = BG, figure_padding = 0)
    W, H = size
    mapw = layout === :hero ? 0.40 : 0.64
    ax = map_axis(fig[1, 1])
    # Map on the right: left panel is drawn in screen space over the figure.
    colsize!(fig.layout, 1, Relative(1.0))
    ax.alignmode = Outside()
    ax.width = Relative(mapw)
    ax.halign = :right
    dark_base!(ax)
    used = [p for i in sp.idx for p in seg(i)]
    ccol = Observable(fill(RGBAf(0, 0, 0, 0), 2 * length(sp.idx)))
    linesegments!(ax, used; color = ccol, linewidth = layout === :hero ? 1.5 : 1.3)
    # Bins (night), cars, freight, buses, taxis, trucks, Metro, emergency.
    bxy = bins.xy
    bcol = Observable(fill(RGBAf(0, 0, 0, 0), length(bxy)))
    scatter!(ax, bxy; color = bcol, markersize = layout === :hero ? 2.2 : 1.8, strokewidth = 0)
    layers = Dict{Symbol,Observable}()
    mk(name, color, size; marker = :circle, glow = false, stroke = 0) = begin
        o = Observable(Point2f[])
        glow && scatter!(ax, o; color = (color, 0.18), markersize = 3 * size, strokewidth = 0, marker)
        scatter!(ax, o; color, markersize = size, strokewidth = stroke, strokecolor = :white, marker)
        layers[name] = o
    end
    s = layout === :hero ? 1.25 : 1.0
    mk(:car, (C_CAR, 0.85), 2.4s)
    mk(:freight, C_FREIGHT, 3.2s; marker = :rect)
    mk(:bus, (C_BUS, 0.8), 2.4s; marker = :rect)
    mk(:taxi_free, (C_TAXI, 0.35), 2.4s)
    mk(:taxi_busy, C_TAXI, 3.2s; glow = true)
    mk(:truck, C_TRUCK, 4.2s; marker = :rect, glow = true)
    mlayers = Dict(l => mk(Symbol(l), METRO[l], 7s; glow = true, stroke = 1.2) for l in METRO_ORDER)
    mk(:amb, C_AMB, 6s; glow = true)
    mk(:fire, C_FIRE, 6s; glow = true)
    flash = Observable(RGBAf(1, 1, 1, 1))

    line_of = Dict(r.vehicle => r.line for r in eachrow(tv) if r.feed == "metro")
    bus_ids = Set(r.vehicle for r in eachrow(tv) if r.feed == "carris")

    # Left panel text.
    x0 = layout === :hero ? 0.055 : 0.035
    clock = Observable("")
    stats = [Observable("") for _ in 1:4]
    if layout === :anim
        text!(fig.scene, x0, 0.92; text = "dyad-agents · Lisbon", space = :relative, font = FONTS.display, fontsize = 26,
              color = :white)
        text!(fig.scene, x0, 0.875; text = "A weekday, every agent on the OSM network", space = :relative,
              fontsize = 13, color = colorant"#C9D3E6")
        text!(fig.scene, x0, 0.70; text = clock, space = :relative, font = FONTS.light, fontsize = 64, color = GLOW)
        labels = ["people travelling", "on the Metro", "waste trucks out", "bins over 80 % full"]
        for (k, (lab, o)) in enumerate(zip(labels, stats))
            y = 0.58 - 0.075 * (k - 1)
            text!(fig.scene, x0, y; text = o, space = :relative, font = FONTS.bold, fontsize = 20, color = :white)
            text!(fig.scene, x0, y - 0.03; text = lab, space = :relative, fontsize = 11.5, color = colorant"#8B97B0")
        end
        legend = [("cars", C_CAR, :circle), ("taxis: free / with passenger", C_TAXI, :circle),
                  ("Carris buses", C_BUS, :rect), ("freight vans", C_FREIGHT, :rect),
                  ("waste trucks", C_TRUCK, :rect), ("ambulance / fire on a call", C_FIRE, :circle)]
        for (k, (lab, c, m)) in enumerate(legend)
            y = 0.25 - 0.032 * (k - 1)
            scatter!(fig.scene, [Point2f(x0 + 0.007, y + 0.006)]; space = :relative, color = c, marker = m, markersize = 7)
            text!(fig.scene, x0 + 0.02, y; text = lab, space = :relative, fontsize = 11, color = colorant"#C9D3E6")
        end
        for (k, l) in enumerate(METRO_ORDER)
            scatter!(fig.scene, [Point2f(x0 + 0.007 + 0.07 * (k - 1), 0.29 + 0.006)]; space = :relative,
                     color = METRO[l], markersize = 8, strokewidth = 1, strokecolor = :white)
            text!(fig.scene, x0 + 0.017 + 0.07 * (k - 1), 0.29; text = l, space = :relative, fontsize = 10,
                  color = colorant"#C9D3E6")
        end
        for (k, f) in enumerate((0.1, 0.5, 0.8, 1.0))
            scatter!(fig.scene, [Point2f(x0 + 0.004 + 0.009 * (k - 1), 0.058 + 0.006)]; space = :relative,
                     color = BIN_CMAP[f], markersize = 5)
        end
        text!(fig.scene, x0 + 0.045, 0.058; text = "bins by fill, empty → full (from 19:00)", space = :relative,
              fontsize = 11, color = colorant"#C9D3E6")
        text!(fig.scene, 0.99, 0.012; text = "10 % synthetic population, counts ×10 · roads by speed / free-flow speed · " * ATTRIB,
              space = :relative, align = (:right, :bottom), fontsize = 9, color = colorant"#5D6A85")
    end

    function update!(t, k)
        b = clamp(searchsortedlast(sp.t, t), 1, length(sp.t))
        b2 = min(b + 1, length(sp.t))
        w = clamp((t - sp.t[b]) / 900, 0, 1)
        cc = ccol[]
        for j in eachindex(sp.idx)
            r = (1 - w) * sp.ratio[j, b] + w * sp.ratio[j, b2]
            c = cong_color(r, sp.vol[j, b] + sp.vol[j, b2])
            cc[2j-1] = c
            cc[2j] = c
        end
        notify(ccol)
        # Bins fade in from 19:00 and out after 06:00 of the next day.
        night = clamp((t - 19 * 3600) / 3600, 0, 1) * clamp((30 * 3600 - t) / 1800, 0, 1)
        kb = clamp(searchsortedlast(bins.t, t), 1, length(bins.t))
        bc = bcol[]
        for i in eachindex(bc)
            f = bins.fill[i, kb] / 100
            c = BIN_CMAP[f]
            bc[i] = RGBAf(c.r, c.g, c.b, night * (0.25 + 0.6 * f))
        end
        notify(bcol)
        r = sample_at(pos, t)
        P = pos.P
        pts = Dict(n => Point2f[] for n in keys(layers))
        on = isodd(k)
        nper = nmetro = ntruck = 0
        for i in r
            f, st, ss, id = P.family[i], P.state[i], P.status[i], P.id[i]
            p = Point2f(P.x[i], P.y[i])
            if f == fam(:car)
                push!(pts[:car], p); nper += 1
            elseif id < 0
                nper += 1
                f == fam(:pt_rider) && st == 1 && (nmetro += 1)
            elseif f == fam(:metro)
                l = get(line_of, id, nothing)
                l === nothing || ss == 2 || push!(pts[Symbol(l)], p)
            elseif f == fam(:bus)
                ss == 2 || push!(pts[:bus], p)
            elseif f == fam(:taxi)
                (ss == 2 && st == 0) || push!(pts[st == 2 ? :taxi_busy : :taxi_free], p)
            elseif f == fam(:freight)
                ss == 2 || push!(pts[:freight], p)
            elseif f == fam(:truck)
                ss == 2 || (push!(pts[:truck], p); ntruck += 1)
            elseif f == fam(:ambulance) || f == fam(:fire)
                st == 1 && (on || ss != 0) && push!(pts[f == fam(:ambulance) ? :amb : :fire], p)
            end
        end
        for (n, o) in layers
            o[] = pts[n]
        end
        clock[] = hhmm(t)
        stats[1][] = thousands(nper / SAMPLE)
        stats[2][] = thousands(nmetro / SAMPLE)
        stats[3][] = string(ntruck)
        stats[4][] = thousands(count(>(80), @view bins.fill[:, kb]))
        return nothing
    end
    return Scene_(fig, update!)
end

function animation(pos, sp, bins, tv)
    sc = city_scene(; size = (960, 600), pos, sp, bins, tv)
    t0, t1 = first(pos.times), last(pos.times)
    raw = joinpath(RUN, "lisbon_agents_day_raw.mp4")
    record(sc.fig, raw, collect(t0:60.0:t1); framerate = 40, compression = 18) do t
        sc.update!(t, round(Int, t / 60))
    end
    encode_animation(raw)
end

# MP4 at 1440 px, every minute; GIF preview at 640 px, every 4th minute (both 36 s).
function encode_animation(raw = joinpath(RUN, "lisbon_agents_day_raw.mp4"))
    mp4 = joinpath(OUT, "lisbon_agents_day.mp4")
    run(`ffmpeg -y -loglevel error -i $raw -vf scale=1440:-2:flags=lanczos -c:v libx264 -crf 30 -preset slow -pix_fmt yuv420p -movflags +faststart $mp4`)
    println("wrote ", mp4, " ", filesize(mp4) ÷ 1024, " KB")
    gif = joinpath(OUT, "lisbon_agents_day.gif")
    run(`ffmpeg -y -loglevel error -i $raw -vf "fps=10,scale=640:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors=64:stats_mode=diff[p];[b][p]paletteuse=dither=none:diff_mode=rectangle" $gif`)
    println("wrote ", gif, " ", filesize(gif) ÷ 1024, " KB")
end

function hero(pos, sp, bins, tv)
    sc = city_scene(; size = (1600, 600), pos, sp, bins, tv, layout = :hero)
    t = 8.5 * 3600
    sc.update!(t, 1)
    f = sc.fig.scene
    text!(f, 0.055, 0.56; text = "dyad-agents", space = :relative, font = FONTS.display, fontsize = 64, color = :white)
    text!(f, 0.305, 0.56; text = "· Lisbon", space = :relative, font = FONTS.light, fontsize = 64, color = GLOW)
    text!(f, 0.057, 0.44; text = "Agent-based city simulation, co-simulated with Dyad", space = :relative, fontsize = 22,
          color = colorant"#C9D3E6")
    chips = ["cars", "Metro", "buses", "taxis", "freight", "emergency", "waste"]
    x = 0.057
    for c in chips
        w = 0.0105 + 0.0062 * length(c)
        poly!(f, Rect2f(x - 0.004, 0.275, w, 0.06); space = :relative, color = colorant"#14213D",
              strokecolor = colorant"#2E4A7A", strokewidth = 1)
        text!(f, x + w / 2 - 0.004, 0.305; text = c, space = :relative, align = (:center, :center), fontsize = 14,
              color = colorant"#DCE6F7")
        x += w + 0.008
    end
    r = sample_at(pos, t)
    ncar = count(i -> pos.P.family[i] == fam(:car), r)
    text!(f, 0.057, 0.17; text = "08:30 on a simulated weekday · $(thousands(ncar / SAMPLE)) cars on the OSM network (10 % sample, ×10)",
          space = :relative, fontsize = 13, color = colorant"#7F8BA3")
    text!(f, 0.99, 0.02; text = ATTRIB, space = :relative, align = (:right, :bottom), fontsize = 10,
          color = colorant"#5D6A85")
    save(joinpath(OUT, "hero_agents.png"), sc.fig; px_per_unit = 1)
    println("wrote hero_agents")
end

# --- static figures ---------------------------------------------------------------------

function congestion(sp)
    light_theme()
    t = 8.5 * 3600
    b = findfirst(>=(t), sp.t)
    r = sp.ratio[:, b]
    v = sp.vol[:, b]
    fig = Figure(size = (1100, 1000))
    slow = count(j -> v[j] > 0 && r[j] < 0.5 && LINKS.highway[sp.idx[j]] in MAJOR, eachindex(r))
    nmaj = count(j -> v[j] > 0 && LINKS.highway[sp.idx[j]] in MAJOR, eachindex(r))
    title!(fig, "Lisbon roads at 08:30", @sprintf(
        "Mean speed as a share of free-flow speed on each link, 08:30–08:45 (cars leaving the link in that window).\n%d of %d used primary-or-larger links run below half their free-flow speed.",
        slow, nmaj))
    ax = Axis(fig[1, 1]; aspect = DataAspect(), limits = (XLIM..., YLIM...))
    hidedecorations!(ax); hidespines!(ax)
    poly!(ax, BOUNDARY; color = colorant"#ECE8E1", strokecolor = colorant"#CFC9BF", strokewidth = 1.2)
    linesegments!(ax, [p for i in ROAD for p in seg(i)]; color = (colorant"#CFC9BF", 0.8), linewidth = 0.4)
    cmap = cgrad([colorant"#B3001B", colorant"#F47230", colorant"#F2C14E", colorant"#9BC9A8"], [0.0, 0.35, 0.6, 1.0])
    order = sortperm(r; rev = true)
    used = [j for j in order if v[j] > 0]
    segs = [p for j in used for p in seg(sp.idx[j])]
    cols = [cmap[clamp(r[j], 0, 1)] for j in used for _ in 1:2]
    wid = [LINKS.highway[sp.idx[j]] in MAJOR ? 2.2 : 0.9 for j in used for _ in 1:2]
    linesegments!(ax, segs; color = cols, linewidth = wid)
    for line in METRO_ORDER
        s = [p for i in RAIL if coalesce(LINKS.ref[i], "") == line for p in seg(i)]
        linesegments!(ax, s; color = (METRO[line], 0.35), linewidth = 1.2, linestyle = :dot)
    end
    Colorbar(fig[1, 2]; colormap = cmap, limits = (0, 1), label = "speed / free-flow speed", height = Relative(0.5),
             ticks = (0:0.25:1, ["0", "0.25", "0.5", "0.75", "1"]))
    credit!(fig, 2, "dyad-agents · scenarios/lisbon/showcase.jl, 10 % population after 3 days of rerouting · " * ATTRIB)
    save_fig(fig, "congestion_peak")
end

function modes(pos)
    light_theme()
    P = pos.P
    cats = ["car (driver)", "Metro (on board)", "public transport (walking, waiting)", "taxi customers", "walk", "bike", "car passenger"]
    cols = [colorant"#257DE0", colorant"#00A88F", colorant"#9BD5C8", colorant"#F2A600", colorant"#F47230",
            colorant"#6A4CE2", colorant"#8FB8FF"]
    hours = 6:29
    M = zeros(length(hours), length(cats))
    for (t, r) in zip(pos.times, pos.ranges)
        h = floor(Int, t / 3600)
        h in hours || continue
        hi = h - 5
        for i in r
            f, id = P.family[i], P.id[i]
            k = f == fam(:car) ? 1 : id >= 0 ? 0 :
                f == fam(:pt_rider) ? (P.state[i] == 1 ? 2 : 3) : f == fam(:other) ? 4 : f == fam(:walk) ? 5 :
                f == fam(:bike) ? 6 : f == fam(:ride) ? 7 : 0
            k > 0 && (M[hi, k] += 1)
        end
    end
    M ./= 60 * SAMPLE                     # mean over the hour's samples, scaled to the city
    fig = Figure(size = (1300, 640))
    pk = argmax(vec(sum(M; dims = 2)))
    title!(fig, "Who is on the move, hour by hour",
           @sprintf("People travelling at any moment, by mode (mean over each hour, 60-s samples, scaled ×10 from the 10 %% sample). Peak %02d–%02d h: %s people, %.0f %% of them driving.\nCars dominate partly because the uncalibrated sample stays congested (see the 08:30 map), so every car trip lasts long.",
                    hours[pk] % 24, (hours[pk] + 1) % 24, thousands(sum(M[pk, :])), 100 * M[pk, 1] / sum(M[pk, :])))
    ax = Axis(fig[1, 1]; ylabel = "people travelling", xticks = (6:2:30, [@sprintf("%02d", h % 24) for h in 6:2:30]),
              limits = (6, 30, 0, nothing), ytickformat = v -> thousands.(v))
    lo = zeros(length(hours))
    x = collect(hours) .+ 0.5
    for k in eachindex(cats)
        hi = lo .+ M[:, k]
        band!(ax, x, lo, hi; color = (cols[k], 0.9), label = cats[k])
        lo = hi
    end
    Legend(fig[1, 2], ax; labelsize = 13)
    credit!(fig, 2, "dyad-agents · scenarios/lisbon/showcase.jl (positions sampled every 60 s, 06:00 → 06:00)")
    save_fig(fig, "modes_by_hour")
end

function metro_load()
    light_theme()
    df = loadrun("metro_load_am.csv")
    fig = Figure(size = (1400, 1050))
    peakload = maximum(df.mean_load)
    daily = sum(loadrun("metro_boardings_hour.csv").boardings)
    title!(fig, "Metro load along each line, morning peak",
           @sprintf("Mean passengers on board after each station, 07:30–09:30 departures, scaled ×10; both directions, the busiest pattern of each. The fullest section carries %.0f\n(%.0f %% of a 6-car train's 800 places): the model under-predicts Metro use, %s boardings in the day against the ~484,000 passengers Metro reports.",
                    peakload, 100 * peakload / 800, thousands(daily)))
    for (k, line) in enumerate(METRO_ORDER)
        d = df[df.line .== line, :]
        g = combine(groupby(d, :route), :runs => maximum => :runs, :pos => maximum => :n, :first_stop => first => :first)
        sort!(g, [:n, :runs]; rev = true)
        picks = Int[]
        for r in eachrow(g)
            any(p -> g.first[findfirst(==(p), g.route)] == r.first, picks) && continue
            push!(picks, r.route)
            length(picks) == 2 && break
        end
        ax = Axis(fig[(k - 1) ÷ 2 + 1, (k - 1) % 2 + 1]; title = "Linha $line", ylabel = "passengers on board",
                  limits = (0.5, nothing, 0, 1.25 * peakload))
        ref = d[d.route .== picks[1], :]
        sort!(ref, :pos)
        for (j, route) in enumerate(picks)
            rr = sort(d[d.route .== route, :], :pos)
            xs = j == 1 ? rr.pos : [findfirst(==(s), ref.stop) for s in rr.stop]
            ok = .!isnothing.(xs)
            ys = rr.mean_load[ok]
            xx = Float64.(xs[ok])
            # load after the stop holds until the next one
            stairs!(ax, xx, ys; step = :post, color = (METRO[line], j == 1 ? 1.0 : 0.55), linewidth = 2.5,
                    label = "→ " * rr.last_stop[1])
        end
        ax.xticks = (1:nrow(ref), ref.stop)
        ax.xticklabelrotation = π / 3.2
        ax.xticklabelsize = 10.5
        axislegend(ax; position = :lt, labelsize = 11)
    end
    credit!(fig, 3, "dyad-agents · scenarios/lisbon/showcase.jl, :pt legs of the 10 % population on the Metro timetable (service date 2026-12-09)")
    save_fig(fig, "metro_load")
end

function waste()
    light_theme()
    rows = NamedTuple[]
    for l in eachline(joinpath(ROOT, "scenarios", "lisbon", "waste", "RESULTS.md"))
        m = match(r"^\| ((?:Fixed|Threshold|Predictive)[^|]*) \| (\d+) \| (\d+) \| (\d+) \| (\d+) % \| (\d+) \| (\d+) \|", l)
        m === nothing && continue
        push!(rows, (label = strip(m[1]), km = parse(Int, m[2]), services = parse(Int, m[4]), fill = parse(Int, m[5]),
                     overflow = parse(Int, m[6])))
    end
    length(rows) == 4 || error("could not parse waste/RESULTS.md")
    short = ["Fixed rounds (status quo)", "Threshold θ = 0.75, 1 h ahead", "Threshold θ = 0.8, 24 h ahead", "Predictive dispatch"]
    cols = [colorant"#8A93A6", colorant"#F2A600", colorant"#F47230", colorant"#00B894"]
    base = rows[1]
    pr = rows[4]
    fig = Figure(size = (1400, 620))
    title!(fig, "Waste collection: what smart dispatch buys in Lisbon",
           @sprintf("Three nights, 66 trucks, 13,645 containers. Predictive dispatch drives %.0f %% more truck-km than fixed rounds (each Valorsul trip is ~30 km),\nbut serves %.0f %% fewer containers, fuller, with %.0f %% fewer overflow bin-hours.",
                    100 * (pr.km / base.km - 1), 100 * (1 - pr.services / base.services), 100 * (1 - pr.overflow / base.overflow)))
    panels = [("truck-km", :km, ""), ("containers serviced", :services, ""), ("mean fill at service", :fill, " %"),
              ("overflow bin-hours", :overflow, "")]
    for (k, (name, f, unit)) in enumerate(panels)
        v = [getfield(r, f) for r in rows]
        ax = Axis(fig[1, k]; title = name, limits = (0.4, 4.6, 0, 1.18 * maximum(v)), ytickformat = x -> thousands.(x),
                  xticksvisible = false, xticklabelsvisible = false, xgridvisible = false)
        barplot!(ax, 1:4, v; color = cols, gap = 0.3)
        for i in 1:4
            lab = thousands(v[i]) * unit
            i > 1 && f != :fill && (lab *= @sprintf("\n%+.0f %%", 100 * (v[i] / v[1] - 1)))
            text!(ax, i, v[i]; text = lab, align = (:center, :bottom), offset = (0, 4), fontsize = 12, color = INK)
        end
    end
    Legend(fig[2, :], [PolyElement(color = c) for c in cols], replace.(short, "\n" => " "); orientation = :horizontal,
           tellwidth = false, labelsize = 13)
    credit!(fig, 3, "dyad-agents · scenarios/lisbon/waste_demo.jl → waste/RESULTS.md (3 simulated nights, 21:00–05:00)")
    save_fig(fig, "waste_strategies")
end

function emergency()
    light_theme()
    df = loadrun("emergency_response.csv")
    on, off = sort(df.response_min[df.priority .== "on"]), sort(df.response_min[df.priority .== "off"])
    q(x, p) = x[clamp(ceil(Int, p * length(x)), 1, length(x))]
    fig = Figure(size = (1300, 620))
    title!(fig, "Emergency response: letting ambulances and fire engines through",
           @sprintf("Dispatch → on scene for the same %d incidents in the same rerouted 10 %% traffic. Priority on: mean %.1f min, p90 %.1f min, %.0f %% within 8 min; off: %.1f, %.1f, %.0f %%.",
                    length(on), mean(on), q(on, 0.9), 100 * count(<=(8), on) / length(on), mean(off), q(off, 0.9),
                    100 * count(<=(8), off) / length(off)))
    ax = Axis(fig[1, 1]; xlabel = "response time (min)", ylabel = "share of incidents reached", limits = (0, nothing, 0, 1.02),
              yticks = (0:0.25:1, ["0", "25 %", "50 %", "75 %", "100 %"]))
    vlines!(ax, 8; color = INK2, linestyle = :dash, linewidth = 1)
    text!(ax, 8.2, 0.05; text = "8 min", fontsize = 12, color = INK2)
    for (x, c, lab) in ((on, C_ON, "priority on (traffic pulls over)"), (off, C_OFF, "priority off (queue with cars)"))
        stairs!(ax, [0; x], [0; (1:length(x)) ./ length(x)]; step = :post, color = c, linewidth = 2.5, label = lab)
    end
    axislegend(ax; position = :rb)
    ax2 = Axis(fig[1, 2]; xlabel = "response time (min)", ylabel = "incidents", title = "distribution")
    edges = 0:1:ceil(Int, max(maximum(on), maximum(off))) + 1
    hist!(ax2, off; bins = edges, color = (C_OFF, 0.55), label = "priority off")
    hist!(ax2, on; bins = edges, color = (C_ON, 0.55), label = "priority on")
    axislegend(ax2; position = :rt)
    colsize!(fig.layout, 1, Relative(0.58))
    credit!(fig, 2, "dyad-agents · scenarios/lisbon/showcase.jl (cars + emergency units, 25 stations, 5 EDs; Poisson incidents)")
    save_fig(fig, "emergency_priority")
end

function equilibrium()
    light_theme()
    df = loadrun("equilibrium.csv")
    star = df.share_star[1]
    fig = Figure(size = (1300, 640))
    title!(fig, "Replanning reaches a Wardrop equilibrium",
           @sprintf("Pigou network: 1,200 drivers choose a short route with a 360 veh/h bottleneck (%.0f s at free flow) or a long one (%.0f s). \nChangeExpBeta + 5 %% ReRoute, innovation off after iteration 80. The share on the short route settles at %.3f against the analytical %.3f.",
                    df.t_top_free_s[1], df.t_bottom_s[1], df.share_top[end], star))
    ax = Axis(fig[1, 1]; xlabel = "iteration", ylabel = "share on the short route", limits = (0, 101, 0.5, 1.02))
    vspan!(ax, 80.5, 101; color = (GRID, 0.6))
    hlines!(ax, star; color = INK2, linestyle = :dash)
    text!(ax, 30, 0.575; text = @sprintf("dashed: Wardrop share %.3f", star), align = (:left, :center), fontsize = 12, color = INK2)
    lines!(ax, df.iteration, df.share_top; color = C_ON, linewidth = 2.5)
    text!(ax, 99, 0.98; text = "selection only", align = (:right, :top), fontsize = 12, color = INK2)
    ax2 = Axis(fig[1, 2]; xlabel = "iteration", ylabel = "mean plan score (utils)", limits = (0, 101, nothing, nothing))
    vspan!(ax2, 80.5, 101; color = (GRID, 0.6))
    band!(ax2, df.iteration, df.avg_worst, df.avg_best; color = (C_ON, 0.15), label = "worst – best plan")
    lines!(ax2, df.iteration, df.avg_executed; color = C_ON, linewidth = 2.5, label = "executed")
    lines!(ax2, df.iteration, df.avg_average; color = C_OFF, linewidth = 1.8, label = "average of plans")
    axislegend(ax2; position = :rb)
    credit!(fig, 2, "dyad-agents · iterate! on pigou_network (the setup of test/test_replanning.jl), seed 2024")
    save_fig(fig, "equilibrium")
end

# --- main ---------------------------------------------------------------------------------

need_pos = any(in(WANT), ("anim", "hero", "modes", "frames"))
need_sp = any(in(WANT), ("anim", "hero", "congestion", "frames"))
pos = need_pos ? load_positions() : nothing
sp = need_sp ? speed_table() : nothing
bins = any(in(WANT), ("anim", "hero", "frames")) ? bins_table() : nothing
tv = any(in(WANT), ("anim", "hero", "frames")) ? loadrun("transit_vehicles.csv") : nothing
"congestion" in WANT && congestion(sp)
"modes" in WANT && modes(pos)
"metro" in WANT && metro_load()
"waste" in WANT && waste()
"emergency" in WANT && emergency()
"equilibrium" in WANT && equilibrium()
"hero" in WANT && hero(pos, sp, bins, tv)
if "frames" in WANT
    sc = city_scene(; size = (960, 600), pos, sp, bins, tv)
    for h in (8.5, 18.0, 23.5, 27.0)
        sc.update!(h * 3600, 1)
        save(joinpath(RUN, "frame_$(h).png"), sc.fig)
    end
end
"anim" in WANT && animation(pos, sp, bins, tv)
"encode" in WANT && encode_animation()

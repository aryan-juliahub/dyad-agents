export Activity, Leg, Plan, PlanElement, Person, Vehicle, VehicleType, Population, DEFAULT_CAR
export add_person!, add_vehicle!, add_vehicle_type!, assign_vehicle!, person_id, vehicle_id
export selected_plan, activities, legs, capacity, pce, max_speed, num_persons
export validate_plan, sample_population
export read_population_json, write_population_json, read_matsim_plans

"""
    Activity(type, link; x = NaN, y = NaN, start_time = NaN, end_time = NaN,
             max_duration = NaN)

An activity of kind `type` (e.g. `:home`, `:work`) performed on link `link`
(internal id), at coordinates `x`, `y` (projected metres; `NaN` means "use
the link"). Times are seconds since midnight, `NaN` when undefined.

The agent leaves the activity at `end_time`, or `start + max_duration`, or the
earlier of the two when both are set. The last activity of a plan has
neither and lasts until the end of the simulation.
"""
struct Activity
    type::Symbol
    link::Int32
    x::Float64
    y::Float64
    start_time::Float64
    end_time::Float64
    max_duration::Float64
end
Activity(type::Symbol, link::Integer; x::Real = NaN, y::Real = NaN, start_time::Real = NaN,
         end_time::Real = NaN, max_duration::Real = NaN) =
    Activity(type, Int32(link), x, y, start_time, end_time, max_duration)

"""
    Leg(mode; route = Int32[], departure_time = NaN, travel_time = NaN)

A trip by `mode` between the surrounding activities.

`route` is the full sequence of link ids driven, starting with the previous
activity's link and ending with the next activity's link (MATSim's
`links` route). A vehicle departs from the end of `route[1]`, traverses
`route[2:end-1]`, and arrives at the end of `route[end]`. A one-element
route means both activities are on the same link. Legs of teleported modes
(not simulated on the network) leave `route` empty and use `travel_time`
when finite, otherwise a beeline estimate.

Mutable so routing and replanning can update `route` and the times in place.
"""
mutable struct Leg
    mode::Symbol
    route::Vector{Int32}
    departure_time::Float64
    travel_time::Float64
end
Leg(mode::Symbol; route = Int32[], departure_time::Real = NaN, travel_time::Real = NaN) =
    Leg(mode, Vector{Int32}(route), departure_time, travel_time)

"An element of a [`Plan`](@ref): an [`Activity`](@ref) or a [`Leg`](@ref)."
const PlanElement = Union{Activity,Leg}

"""
    Plan(elements = PlanElement[]; score = NaN)

A daily plan: activities and legs alternating, starting and ending with an
activity. `score` is the utility from the last execution (`NaN` if never
scored).
"""
mutable struct Plan
    elements::Vector{PlanElement}
    score::Float64
end
Plan(elements = PlanElement[]; score::Real = NaN) = Plan(convert(Vector{PlanElement}, elements), score)

"Activities of `plan`, in order."
activities(p::Plan) = Activity[e for e in p.elements if e isa Activity]
"Legs of `plan`, in order."
legs(p::Plan) = Leg[e for e in p.elements if e isa Leg]

"""
    VehicleType(id; capacity = 4, pce = 1.0, max_speed_mps = Inf, length_m = 7.5,
                priority = false)

A vehicle kind. `capacity` is the number of persons it carries including
the driver; `pce` is its passenger-car equivalent, used for both link flow
and storage; `max_speed_mps` caps link free speed. `priority` vehicles
(emergency services) bypass link queues in the simulation: see
`docs/controllers.md`.
"""
struct VehicleType
    id::Symbol
    capacity::Int
    pce::Float64
    max_speed_mps::Float64
    length_m::Float64
    priority::Bool
end
VehicleType(id::Symbol, capacity::Integer, pce::Real, max_speed_mps::Real, length_m::Real) =
    VehicleType(id, capacity, pce, max_speed_mps, length_m, false)
VehicleType(id::Symbol; capacity::Integer = 4, pce::Real = 1.0, max_speed_mps::Real = Inf, length_m::Real = 7.5,
            priority::Bool = false) =
    VehicleType(id, capacity, pce, max_speed_mps, length_m, priority)

"The default private car type: 4 seats, 1 PCE, no speed cap."
const DEFAULT_CAR = VehicleType(:car)

"""
    Vehicle(id, name, type::VehicleType)

A vehicle. `id` is the 1-based index in `population.vehicles`, `name` its
external id. Capacity, PCE and speed come from its type: see
[`capacity`](@ref), [`pce`](@ref), [`max_speed`](@ref).
"""
struct Vehicle
    id::Int32
    name::String
    type::VehicleType
end

"Passenger capacity of a vehicle (including the driver)."
capacity(v::Vehicle) = v.type.capacity
"Passenger-car equivalents of a vehicle."
pce(v::Vehicle) = v.type.pce
"Maximum speed of a vehicle in m/s."
max_speed(v::Vehicle) = v.type.max_speed_mps

"""
    Person(id, name, attributes, plans, selected, vehicles)

An agent. `id` is the 1-based index in `population.persons`, `name` its
external id. `attributes` holds free-form data (age, income, parish, …).
`plans[selected]` is executed. `vehicles` maps a network mode to the
vehicle id the person drives for it; a person without an entry gets a
private [`DEFAULT_CAR`](@ref) from the simulator.
"""
mutable struct Person
    id::Int32
    name::String
    attributes::Dict{String,Any}
    plans::Vector{Plan}
    selected::Int
    vehicles::Dict{Symbol,Int32}
end

"The plan a person executes."
selected_plan(p::Person) = p.plans[p.selected]

"""
    Population()

Persons, vehicles and vehicle types of a scenario, with name → id lookups
(`person_index`, `vehicle_index`). `vehicle_types` is keyed by type id.
"""
struct Population
    persons::Vector{Person}
    person_index::Dict{String,Int32}
    vehicles::Vector{Vehicle}
    vehicle_index::Dict{String,Int32}
    vehicle_types::Dict{Symbol,VehicleType}
end
Population() = Population(Person[], Dict{String,Int32}(), Vehicle[], Dict{String,Int32}(),
                          Dict{Symbol,VehicleType}(:car => DEFAULT_CAR))

num_persons(pop::Population) = length(pop.persons)
Base.show(io::IO, pop::Population) =
    print(io, "Population(", num_persons(pop), " persons, ", length(pop.vehicles), " vehicles)")

person_id(pop::Population, name::AbstractString) = get(() -> throw(KeyError(name)), pop.person_index, name)
person_id(pop::Population, id::Integer) = Int32(id)
vehicle_id(pop::Population, name::AbstractString) = get(() -> throw(KeyError(name)), pop.vehicle_index, name)
vehicle_id(pop::Population, id::Integer) = Int32(id)

"""
    add_person!(pop, name; attributes = Dict(), plans = Plan[], selected = 1) -> Int32

Append a person and return its internal id.
"""
function add_person!(pop::Population, name::AbstractString; attributes = Dict{String,Any}(),
                     plans = Plan[], selected::Integer = 1)
    haskey(pop.person_index, name) && throw(ArgumentError("duplicate person id $(repr(name))"))
    id = Int32(num_persons(pop) + 1)
    push!(pop.persons, Person(id, String(name), Dict{String,Any}(attributes), Vector{Plan}(plans),
                              selected, Dict{Symbol,Int32}()))
    pop.person_index[String(name)] = id
    return id
end

"Register a vehicle type (replacing one with the same id)."
add_vehicle_type!(pop::Population, vt::VehicleType) = (pop.vehicle_types[vt.id] = vt; vt)

"""
    add_vehicle!(pop, name, type = :car) -> Int32

Append a vehicle of a registered type (a `Symbol` key of
`pop.vehicle_types`, or a [`VehicleType`](@ref), which gets registered).
"""
function add_vehicle!(pop::Population, name::AbstractString, type::Symbol = :car)
    haskey(pop.vehicle_index, name) && throw(ArgumentError("duplicate vehicle id $(repr(name))"))
    vt = get(() -> throw(ArgumentError("unknown vehicle type $(repr(type))")), pop.vehicle_types, type)
    id = Int32(length(pop.vehicles) + 1)
    push!(pop.vehicles, Vehicle(id, String(name), vt))
    pop.vehicle_index[String(name)] = id
    return id
end
add_vehicle!(pop::Population, name::AbstractString, vt::VehicleType) =
    (add_vehicle_type!(pop, vt); add_vehicle!(pop, name, vt.id))

"Make `person` drive `vehicle` for legs of `mode`."
assign_vehicle!(pop::Population, person, mode::Symbol, vehicle) =
    (pop.persons[person_id(pop, person)].vehicles[mode] = vehicle_id(pop, vehicle); nothing)

"""
    validate_plan(plan, net; network_modes = (:car,))

Throw an `ArgumentError` unless `plan` alternates activities and legs,
starts and ends with an activity, refers only to existing links, and every
non-empty route of a network-mode leg starts at the previous activity's
link, ends at the next one's, is connected, and only uses links allowing
the mode.
"""
function validate_plan(plan::Plan, net::Network; network_modes = (:car,))
    els = plan.elements
    isempty(els) && throw(ArgumentError("empty plan"))
    for (i, e) in enumerate(els)
        isodd(i) == (e isa Activity) || throw(ArgumentError("plan element $i: activities and legs must alternate, starting with an activity"))
    end
    els[end] isa Activity || throw(ArgumentError("plan must end with an activity"))
    for (i, e) in enumerate(els)
        if e isa Activity
            1 <= e.link <= num_links(net) || throw(ArgumentError("plan element $i: unknown link $(e.link)"))
        elseif e.mode in network_modes && !isempty(e.route)
            r = e.route
            r[1] == els[i-1].link || throw(ArgumentError("plan element $i: route must start at the previous activity's link"))
            r[end] == els[i+1].link || throw(ArgumentError("plan element $i: route must end at the next activity's link"))
            for k in eachindex(r)
                1 <= r[k] <= num_links(net) || throw(ArgumentError("plan element $i: unknown link $(r[k])"))
                hasmode(net.links[r[k]], e.mode) || throw(ArgumentError("plan element $i: link $(net.links[r[k]].name) does not allow $(e.mode)"))
                k > 1 && net.links[r[k-1]].to != net.links[r[k]].from &&
                    throw(ArgumentError("plan element $i: route is not connected at $(net.links[r[k]].name)"))
            end
        end
    end
    return nothing
end

"""
    sample_population(pop, fraction; rng) -> Population

Keep each person independently with probability `fraction` (MATSim-style
1 % / 10 % samples). Persons are renumbered; vehicles and types are kept
as they are. Pair with `SimConfig(flow_capacity_factor = fraction,
storage_capacity_factor = fraction)`.
"""
function sample_population(pop::Population, fraction::Real; rng::AbstractRNG)
    0 <= fraction <= 1 || throw(ArgumentError("fraction must be in [0, 1]"))
    out = Population(Person[], Dict{String,Int32}(), copy(pop.vehicles), copy(pop.vehicle_index),
                     copy(pop.vehicle_types))
    for p in pop.persons
        rand(rng) < fraction || continue
        id = Int32(num_persons(out) + 1)
        push!(out.persons, Person(id, p.name, copy(p.attributes), deepcopy(p.plans), p.selected, copy(p.vehicles)))
        out.person_index[p.name] = id
    end
    return out
end

# --- JSON format (docs/formats.md) -----------------------------------------

_jtime(x::Float64) = isnan(x) ? nothing : x
_jtime(::Nothing) = NaN
_jtime(x::Real) = Float64(x)
_jget(d, k, default) = (v = get(d, k, nothing); v === nothing ? default : v)

function _element_json(e::Activity, net::Network)
    return Dict{String,Any}("kind" => "activity", "type" => String(e.type), "link" => net.links[e.link].name,
                            "x" => _jtime(e.x), "y" => _jtime(e.y), "start_time" => _jtime(e.start_time),
                            "end_time" => _jtime(e.end_time), "max_duration" => _jtime(e.max_duration))
end
function _element_json(e::Leg, net::Network)
    return Dict{String,Any}("kind" => "leg", "mode" => String(e.mode), "route" => [net.links[l].name for l in e.route],
                            "departure_time" => _jtime(e.departure_time), "travel_time" => _jtime(e.travel_time))
end

"""
    write_population_json(path, pop, net)

Write `pop` in the DyadAgents population JSON format (`docs/formats.md`).
Links are written by external name, so the file goes with `net`. A path
ending in `.gz` is written gzip-compressed.
"""
function write_population_json(path::AbstractString, pop::Population, net::Network)
    doc = Dict{String,Any}(
        "format" => "dyadagents-population", "version" => 1,
        "vehicle_types" => [Dict{String,Any}("id" => String(vt.id), "capacity" => vt.capacity, "pce" => vt.pce,
                                             "max_speed_mps" => isfinite(vt.max_speed_mps) ? vt.max_speed_mps : nothing,
                                             "length_m" => vt.length_m, "priority" => vt.priority)
                            for vt in sort!(collect(values(pop.vehicle_types)); by = vt -> vt.id)],
        "vehicles" => [Dict{String,Any}("id" => v.name, "type" => String(v.type.id)) for v in pop.vehicles],
        "persons" => [Dict{String,Any}(
            "id" => p.name, "attributes" => p.attributes, "selected" => p.selected,
            "vehicles" => Dict{String,Any}(String(m) => pop.vehicles[v].name for (m, v) in p.vehicles),
            "plans" => [Dict{String,Any}("score" => _jtime(pl.score),
                                         "elements" => [_element_json(e, net) for e in pl.elements])
                        for pl in p.plans],
        ) for p in pop.persons],
    )
    open(path, "w") do io
        if endswith(path, ".gz")
            gz = CodecZlib.GzipCompressorStream(io; level = 9)
            JSON.json(gz, doc; pretty = true)
            close(gz)
        else
            JSON.json(io, doc; pretty = true)
        end
    end
    return path
end

"""
    read_population_json(path, net) -> Population

Read the DyadAgents population JSON format (`docs/formats.md`), resolving
link names against `net`. Gzip-compressed files are read transparently.
"""
function read_population_json(path::AbstractString, net::Network)
    bytes = read(path)
    length(bytes) >= 2 && bytes[1] == 0x1f && bytes[2] == 0x8b &&
        (bytes = CodecZlib.transcode(CodecZlib.GzipDecompressor, bytes))
    doc = JSON.parse(String(bytes))
    get(doc, "format", "") == "dyadagents-population" || throw(ArgumentError("$path is not a dyadagents-population file"))
    pop = Population()
    for t in _jget(doc, "vehicle_types", [])
        add_vehicle_type!(pop, VehicleType(Symbol(t["id"]); capacity = _jget(t, "capacity", 4), pce = _jget(t, "pce", 1.0),
                                           max_speed_mps = _jget(t, "max_speed_mps", Inf),
                                           length_m = _jget(t, "length_m", 7.5),
                                           priority = _jget(t, "priority", false)))
    end
    for v in _jget(doc, "vehicles", [])
        add_vehicle!(pop, v["id"], Symbol(_jget(v, "type", "car")))
    end
    for p in _jget(doc, "persons", [])
        plans = Plan[]
        for pl in _jget(p, "plans", [])
            els = PlanElement[]
            for e in pl["elements"]
                if e["kind"] == "activity"
                    push!(els, Activity(Symbol(e["type"]), link_id(net, e["link"]);
                                        x = _jtime(get(e, "x", nothing)), y = _jtime(get(e, "y", nothing)),
                                        start_time = _jtime(get(e, "start_time", nothing)),
                                        end_time = _jtime(get(e, "end_time", nothing)),
                                        max_duration = _jtime(get(e, "max_duration", nothing))))
                elseif e["kind"] == "leg"
                    push!(els, Leg(Symbol(e["mode"]); route = Int32[link_id(net, l) for l in _jget(e, "route", [])],
                                   departure_time = _jtime(get(e, "departure_time", nothing)),
                                   travel_time = _jtime(get(e, "travel_time", nothing))))
                else
                    throw(ArgumentError("unknown plan element kind $(repr(e["kind"]))"))
                end
            end
            push!(plans, Plan(els; score = _jtime(get(pl, "score", nothing))))
        end
        attrs = Dict{String,Any}(String(k) => v for (k, v) in _jget(p, "attributes", Dict()))
        id = add_person!(pop, p["id"]; attributes = attrs, plans, selected = _jget(p, "selected", 1))
        for (m, v) in _jget(p, "vehicles", Dict())
            assign_vehicle!(pop, id, Symbol(m), vehicle_id(pop, v))
        end
    end
    return pop
end

# --- MATSim plans.xml -------------------------------------------------------

function _matsim_attr_value(class::AbstractString, s::AbstractString)
    class in ("java.lang.Double", "java.lang.Float") && return parse(Float64, s)
    class in ("java.lang.Integer", "java.lang.Long") && return parse(Int, s)
    class == "java.lang.Boolean" && return parse(Bool, s)
    return String(s)
end

_mtime(a, k) = parse_matsim_time(get(a, k, ""))
_mfloat(a, k) = haskey(a, k) ? parse(Float64, a[k]) : NaN

"""
    read_matsim_plans(path, net; selected_only = false) -> Population

Import a MATSim `plans.xml` / `population.xml` (v4–v6, uncompressed):
persons with `<attributes>`, plans with `<activity>`/`<act>` (type, link,
x, y, start_time, end_time, max_dur) and `<leg>` (mode, dep_time,
trav_time) with `links` routes. Other route types become empty routes.
With `selected_only`, only each person's selected plan is kept.
"""
function read_matsim_plans(path::AbstractString, net::Network; selected_only::Bool = false)
    pop = Population()
    person = nothing
    attrs = Dict{String,Any}()
    plans = Plan[]
    selected = 1
    plan = nothing
    inplan = false
    attr_tag = nothing
    route_type = ""
    foreach_xml(path) do tag, text
        n = tag.name
        a = tag.attrs
        if !tag.closing
            if n == "person"
                person = a["id"]
                attrs = Dict{String,Any}(k => v for (k, v) in a if k != "id")
                plans = Plan[]
                selected = 1
            elseif n == "attribute"
                attr_tag = a
            elseif n == "plan"
                plan = Plan(; score = _mfloat(a, "score"))
                inplan = true
                get(a, "selected", "no") == "yes" && (selected = length(plans) + 1)
            elseif inplan && (n == "activity" || n == "act")
                push!(plan.elements, Activity(Symbol(a["type"]), haskey(a, "link") ? link_id(net, a["link"]) : 0;
                                              x = _mfloat(a, "x"), y = _mfloat(a, "y"),
                                              start_time = _mtime(a, "start_time"), end_time = _mtime(a, "end_time"),
                                              max_duration = _mtime(a, "max_dur")))
            elseif inplan && n == "leg"
                push!(plan.elements, Leg(Symbol(a["mode"]); departure_time = _mtime(a, "dep_time"),
                                         travel_time = _mtime(a, "trav_time")))
            elseif inplan && n == "route"
                route_type = get(a, "type", "links")
            end
            tag.selfclosing || return
        end
        if n == "attribute" && attr_tag !== nothing && !inplan
            attrs[attr_tag["name"]] = _matsim_attr_value(get(attr_tag, "class", "java.lang.String"), text)
            attr_tag = nothing
        elseif n == "route" && route_type == "links" && !isempty(text)
            plan.elements[end].route = Int32[link_id(net, s) for s in split(text)]
        elseif n == "plan"
            push!(plans, plan)
            inplan = false
        elseif n == "person"
            if selected_only && !isempty(plans)
                plans = [plans[selected]]
                selected = 1
            end
            add_person!(pop, person; attributes = attrs, plans, selected)
        end
    end
    return pop
end

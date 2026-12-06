export Event, event_type, event_time
export ActivityEnd, ActivityStart, PersonDeparture, PersonArrival, PersonStuck
export LinkEnter, LinkLeave, VehicleEntersTraffic, VehicleLeavesTraffic
export PersonEntersVehicle, PersonLeavesVehicle
export VehicleArrivesStop, VehicleDepartsStop, ControllerEvent
export EventBus, subscribe!, unsubscribe!, emit!, handle!, reset!
export EventLog, write_events_csv, LinkVolumeCounter, TripCounter
export departed, arrived, stuck, en_route, mean_travel_time, link_volumes

"""
    Event

Supertype of everything the simulation reports. Every concrete event is an
immutable struct whose first field is `time::Float64` (seconds since
midnight). Person, vehicle and link fields hold internal `Int32` ids.

To add an event (transit, waste, services, …): define
`struct BinEmptied <: Event; time::Float64; …; end` and a method
`DyadAgents.event_type(::Type{BinEmptied}) = "BinEmptied"`. Handlers that
don't know it ignore it, and [`write_events_csv`](@ref) writes its extra
fields as `key=value` pairs.
"""
abstract type Event end

"Time of an event in seconds since midnight."
event_time(e::Event) = e.time

"""
    event_type(e_or_T) -> String

The type name written to event files (MATSim's `type` attribute for the
core events). Defaults to the struct name.
"""
event_type(::Type{T}) where {T<:Event} = String(nameof(T))
event_type(e::Event) = event_type(typeof(e))

"A person ends an activity (not emitted for activities that never end)."
struct ActivityEnd <: Event
    time::Float64
    person::Int32
    link::Int32
    acttype::Symbol
end
"A person starts an activity (not emitted for the first activity of a plan)."
struct ActivityStart <: Event
    time::Float64
    person::Int32
    link::Int32
    acttype::Symbol
end
"A person starts a leg."
struct PersonDeparture <: Event
    time::Float64
    person::Int32
    link::Int32
    mode::Symbol
end
"A person finishes a leg."
struct PersonArrival <: Event
    time::Float64
    person::Int32
    link::Int32
    mode::Symbol
end
"A person (and their vehicle) is removed after being stuck; the plan is aborted."
struct PersonStuck <: Event
    time::Float64
    person::Int32
    link::Int32
    mode::Symbol
end
"A vehicle enters a link (not emitted for the departure link)."
struct LinkEnter <: Event
    time::Float64
    vehicle::Int32
    link::Int32
end
"A vehicle leaves a link (emitted for the departure link, not the arrival link)."
struct LinkLeave <: Event
    time::Float64
    vehicle::Int32
    link::Int32
end
"A vehicle is placed at the end of its departure link and starts competing for space."
struct VehicleEntersTraffic <: Event
    time::Float64
    person::Int32
    vehicle::Int32
    link::Int32
    mode::Symbol
end
"A vehicle reaches the end of its arrival link and leaves the network."
struct VehicleLeavesTraffic <: Event
    time::Float64
    person::Int32
    vehicle::Int32
    link::Int32
    mode::Symbol
end
struct PersonEntersVehicle <: Event
    time::Float64
    person::Int32
    vehicle::Int32
end
struct PersonLeavesVehicle <: Event
    time::Float64
    person::Int32
    vehicle::Int32
end

"A controlled vehicle starts a [`Stop`](@ref) at the end of `link`; `tag` names the stop's purpose."
struct VehicleArrivesStop <: Event
    time::Float64
    vehicle::Int32
    link::Int32
    tag::Symbol
end
"A controlled vehicle ends a [`Stop`](@ref) at the end of `link`."
struct VehicleDepartsStop <: Event
    time::Float64
    vehicle::Int32
    link::Int32
    tag::Symbol
end
"""
    ControllerEvent(time, vehicle, kind::Symbol, data::NamedTuple)

A domain event reported by a vehicle controller (`:pickup`, `:bin_emptied`,
…), so domains need no event type of their own. `vehicle` is 0 when the
event concerns no single vehicle. CSV output writes `kind` and `data` as
extra fields.
"""
struct ControllerEvent{D<:NamedTuple} <: Event
    time::Float64
    vehicle::Int32
    kind::Symbol
    data::D
end
ControllerEvent(time::Real, vehicle::Integer, kind::Symbol, data::NamedTuple = NamedTuple()) =
    ControllerEvent(Float64(time), Int32(vehicle), kind, data)
event_type(::Type{<:ControllerEvent}) = "ControllerEvent"

event_type(::Type{ActivityEnd}) = "actend"
event_type(::Type{ActivityStart}) = "actstart"
event_type(::Type{PersonDeparture}) = "departure"
event_type(::Type{PersonArrival}) = "arrival"
event_type(::Type{PersonStuck}) = "stuckAndAbort"
event_type(::Type{LinkEnter}) = "entered link"
event_type(::Type{LinkLeave}) = "left link"
event_type(::Type{VehicleEntersTraffic}) = "vehicle enters traffic"
event_type(::Type{VehicleLeavesTraffic}) = "vehicle leaves traffic"
event_type(::Type{PersonEntersVehicle}) = "PersonEntersVehicle"
event_type(::Type{PersonLeavesVehicle}) = "PersonLeavesVehicle"

# --- bus ----------------------------------------------------------------------

"""
    handle!(handler, event)

Process one event. Define methods for the event types a handler cares
about; the fallback ignores everything else. A plain function subscribed
with [`subscribe!`](@ref) is called as `f(event)` for every event.
"""
handle!(::Any, ::Event) = nothing
handle!(f::Function, e::Event) = (f(e); nothing)

"""
    reset!(handler)

Clear a handler's state between iterations. The fallback does nothing.
"""
reset!(::Any) = nothing

"""
    EventBus()

Synchronous event dispatcher. Handlers are called in subscription order
for every [`emit!`](@ref)ed event, so a run is reproducible given the
simulation's RNG.
"""
struct EventBus
    handlers::Vector{Any}
end
EventBus() = EventBus(Any[])

"Add `handler` to `bus` and return the handler."
subscribe!(bus::EventBus, handler) = (push!(bus.handlers, handler); handler)
"Remove `handler` (by identity) from `bus`."
unsubscribe!(bus::EventBus, handler) = (filter!(h -> h !== handler, bus.handlers); bus)

"Deliver `event` to every handler on `bus`."
@inline function emit!(bus::EventBus, e::Event)
    for h in bus.handlers
        handle!(h, e)
    end
    return nothing
end

Base.empty!(bus::EventBus) = (empty!(bus.handlers); bus)
reset!(bus::EventBus) = (foreach(reset!, bus.handlers); bus)

# --- built-in handlers --------------------------------------------------------

"""
    EventLog()

Collects every event in `log.events`. Write it with
[`write_events_csv`](@ref).
"""
struct EventLog
    events::Vector{Event}
end
EventLog() = EventLog(Event[])
handle!(log::EventLog, e::Event) = (push!(log.events, e); nothing)
reset!(log::EventLog) = (empty!(log.events); log)
Base.length(log::EventLog) = length(log.events)

const _CSV_COLUMNS = (:time, :person, :vehicle, :link, :mode, :acttype)

_csvcell(x) = string(x)
_csvcell(x::Float64) = isinteger(x) ? string(Int64(x)) : string(x)

function _csvescape(s::AbstractString)
    any(c -> c in (',', '"', '\n'), s) || return s
    return "\"" * replace(s, "\"" => "\"\"") * "\""
end

"""
    write_events_csv(io_or_path, events; network = nothing, population = nothing)

Write events as CSV with columns `time,type,person,vehicle,link,mode,acttype,extra`.
Empty cells mean the event has no such field; any other fields go into
`extra` as `key=value` pairs separated by `;`. Ids are internal; pass
`network` / `population` to write link / person / vehicle names instead.
`events` may be an [`EventLog`](@ref) or a vector of events.
"""
write_events_csv(path::AbstractString, events; kw...) = open(io -> write_events_csv(io, events; kw...), path, "w")
write_events_csv(io::IO, log::EventLog; kw...) = write_events_csv(io, log.events; kw...)

function write_events_csv(io::IO, events::AbstractVector{<:Event}; network = nothing, population = nothing)
    println(io, "time,type,person,vehicle,link,mode,acttype,extra")
    for e in events
        T = typeof(e)
        cell(f) = if !hasfield(T, f)
            ""
        elseif f === :link && network !== nothing
            network.links[getfield(e, f)].name
        elseif f === :person && population !== nothing && getfield(e, f) > 0
            population.persons[getfield(e, f)].name
        elseif f === :vehicle && population !== nothing && getfield(e, f) <= length(population.vehicles)
            population.vehicles[getfield(e, f)].name
        else
            _csvcell(getfield(e, f))
        end
        extra = join(("$(f)=$(_csvcell(getfield(e, f)))" for f in fieldnames(T) if !(f in _CSV_COLUMNS)), ';')
        print(io, cell(:time), ',', _csvescape(event_type(e)))
        for f in (:person, :vehicle, :link, :mode, :acttype)
            print(io, ',', _csvescape(cell(f)))
        end
        println(io, ',', _csvescape(extra))
    end
    return nothing
end

"""
    LinkVolumeCounter(nlinks; bin = 3600.0, nbins = 30)
    LinkVolumeCounter(network; bin = 3600.0, nbins = 30)

Counts [`LinkEnter`](@ref) events per link in `bin`-second slots:
`counts[link, k]` covers `[(k-1)*bin, k*bin)`. Events after the last slot
are ignored. See [`link_volumes`](@ref).
"""
struct LinkVolumeCounter
    bin::Float64
    counts::Matrix{Int}
end
LinkVolumeCounter(nlinks::Integer; bin::Real = 3600.0, nbins::Integer = 30) =
    LinkVolumeCounter(Float64(bin), zeros(Int, nlinks, nbins))
LinkVolumeCounter(net::Network; kw...) = LinkVolumeCounter(num_links(net); kw...)

function handle!(c::LinkVolumeCounter, e::LinkEnter)
    k = floor(Int, e.time / c.bin) + 1
    1 <= k <= size(c.counts, 2) && (c.counts[e.link, k] += 1)
    return nothing
end
reset!(c::LinkVolumeCounter) = (fill!(c.counts, 0); c)

"Vector of per-slot volumes of `link` (total over the day if `total = true`)."
link_volumes(c::LinkVolumeCounter, link::Integer; total::Bool = false) =
    total ? sum(@view c.counts[link, :]) : c.counts[link, :]

"""
    TripCounter()

Counts departures, arrivals and stuck agents per mode, and sums trip travel
times. Queries: [`departed`](@ref), [`arrived`](@ref), [`stuck`](@ref),
[`en_route`](@ref), [`mean_travel_time`](@ref).
"""
struct TripCounter
    departures::Dict{Symbol,Int}
    arrivals::Dict{Symbol,Int}
    stucks::Dict{Symbol,Int}
    travel_time::Dict{Symbol,Float64}
    departed_at::Dict{Int32,Float64}
end
TripCounter() = TripCounter(Dict{Symbol,Int}(), Dict{Symbol,Int}(), Dict{Symbol,Int}(),
                            Dict{Symbol,Float64}(), Dict{Int32,Float64}())

function handle!(c::TripCounter, e::PersonDeparture)
    c.departures[e.mode] = get(c.departures, e.mode, 0) + 1
    c.departed_at[e.person] = e.time
    return nothing
end
function handle!(c::TripCounter, e::PersonArrival)
    c.arrivals[e.mode] = get(c.arrivals, e.mode, 0) + 1
    t0 = pop!(c.departed_at, e.person, e.time)
    c.travel_time[e.mode] = get(c.travel_time, e.mode, 0.0) + (e.time - t0)
    return nothing
end
function handle!(c::TripCounter, e::PersonStuck)
    c.stucks[e.mode] = get(c.stucks, e.mode, 0) + 1
    delete!(c.departed_at, e.person)
    return nothing
end
function reset!(c::TripCounter)
    foreach(empty!, (c.departures, c.arrivals, c.stucks, c.travel_time, c.departed_at))
    return c
end

_count(d, mode) = mode === nothing ? sum(values(d); init = 0) : get(d, mode, 0)
"Number of departures (of `mode`, or all modes)."
departed(c::TripCounter, mode = nothing) = _count(c.departures, mode)
"Number of arrivals (of `mode`, or all modes)."
arrived(c::TripCounter, mode = nothing) = _count(c.arrivals, mode)
"Number of agents removed as stuck (of `mode`, or all modes)."
stuck(c::TripCounter, mode = nothing) = _count(c.stucks, mode)
"Trips started but neither arrived nor stuck."
en_route(c::TripCounter, mode = nothing) = departed(c, mode) - arrived(c, mode) - stuck(c, mode)
"Mean travel time in seconds of arrived trips of `mode` (`NaN` if none)."
mean_travel_time(c::TripCounter, mode::Symbol) =
    (n = arrived(c, mode); n == 0 ? NaN : c.travel_time[mode] / n)

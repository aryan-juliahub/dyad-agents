struct BinEmptied <: Event
    time::Float64
    bin::Int32
    link::Int32
    kg::Float64
end
DyadAgents.event_type(::Type{BinEmptied}) = "BinEmptied"

@testset "event bus and handlers" begin
    bus = EventBus()
    log = subscribe!(bus, EventLog())
    vols = subscribe!(bus, LinkVolumeCounter(3; bin = 3600, nbins = 2))
    trips = subscribe!(bus, TripCounter())
    seen = Event[]
    f = subscribe!(bus, e -> push!(seen, e))
    evs = Event[PersonDeparture(10.0, 1, 1, :car), LinkLeave(11.0, 1, 1), LinkEnter(11.0, 1, 2),
                LinkEnter(3700.0, 2, 2), LinkEnter(9000.0, 3, 2), PersonArrival(70.0, 1, 3, :car),
                PersonDeparture(20.0, 2, 1, :walk), PersonDeparture(30.0, 3, 1, :car),
                PersonStuck(40.0, 3, 1, :car), BinEmptied(50.5, 7, 2, 12.25)]
    foreach(e -> emit!(bus, e), evs)
    @test log.events == evs && seen == evs
    @test link_volumes(vols, 2) == [1, 1]
    @test link_volumes(vols, 2; total = true) == 2
    @test departed(trips) == 3 && departed(trips, :car) == 2
    @test arrived(trips) == 1 && stuck(trips, :car) == 1
    @test en_route(trips) == 1 && en_route(trips, :walk) == 1
    @test mean_travel_time(trips, :car) == 60.0
    @test isnan(mean_travel_time(trips, :walk))
    @test event_type(evs[2]) == "left link" && event_type(evs[end]) == "BinEmptied"
    unsubscribe!(bus, f)
    emit!(bus, LinkEnter(1.0, 1, 1))
    @test length(seen) == length(evs) && length(log) == length(evs) + 1
    reset!(bus)
    @test isempty(log.events) && departed(trips) == 0 && all(iszero, vols.counts)

    io = IOBuffer()
    write_events_csv(io, evs[[1, 2, 10]])
    lines = split(String(take!(io)), '\n'; keepempty = false)
    @test lines[1] == "time,type,person,vehicle,link,mode,acttype,extra"
    @test lines[2] == "10,departure,1,,1,car,,"
    @test lines[3] == "11,left link,,1,1,,,"
    @test lines[4] == "50.5,BinEmptied,,,2,,,bin=7;kg=12.25"
end

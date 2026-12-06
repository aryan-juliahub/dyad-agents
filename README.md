# DyadAgents.jl

[![CI](https://github.com/aryan-juliahub/dyad-agents/actions/workflows/CI.yml/badge.svg)](https://github.com/aryan-juliahub/dyad-agents/actions/workflows/CI.yml)

Agent-based city simulation in Julia, in the style of
[MATSim](https://matsim.org): people follow daily activity plans and drive
through a queue-based traffic model. Later milestones add transit, waste
trucks and bins, freight, taxis and emergency services, plus co-evolutionary
replanning. The goal is to co-simulate with a Dyad / ModelingToolkit city
model (dyad-city's Lisbon) in both directions.

**Status: M0 (scaffold).** The network, population, event stream and a basic
car queue simulator work and are tested. Routing, transit, waste, services,
replanning, output and the ModelingToolkit coupling are documented stubs.

```julia
using DyadAgents

net = bottleneck_network(capacity_vph = 1800)
pop = Population()
add_trips!(pop, net, 500; route = ["in", "bottleneck", "out"], departure = 8 * 3600)

sim = QSim(net, pop; config = SimConfig(stuck_time = Inf))
trips = subscribe!(sim.bus, TripCounter())
log = subscribe!(sim.bus, EventLog())
run!(sim)

arrived(trips), mean_travel_time(trips, :car)
write_events_csv("events.csv", log; network = net, population = pop)
```

- File formats: [`docs/formats.md`](docs/formats.md)
- Module map and conventions: [`CONTRIBUTING.md`](CONTRIBUTING.md)

MIT licensed.

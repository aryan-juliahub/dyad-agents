[out:json][timeout:300];
(
 nwr["power"="plant"]["plant:source"="waste"](38.75,-9.15,38.90,-9.0);
 nwr["name"~"Valorsul|Higiene Urbana|Limpeza Urbana|Recolha|Resíduos|CTRSU",i](38.65,-9.3,38.90,-9.0);
 nwr["amenity"="waste_transfer_station"](38.65,-9.3,38.90,-9.0);
 nwr["landuse"="depot"](38.68,-9.24,38.80,-9.08);
 nwr["amenity"="recycling"]["recycling_type"="centre"](38.68,-9.24,38.80,-9.08);
);
out center tags;

# Minimal streaming tokenizer for the flat XML that MATSim writes. It handles
# start/end/self-closing tags with double- or single-quoted attributes, text
# between tags, comments, the prolog and DOCTYPE; no entities beyond the five
# predefined ones, no CDATA, no namespaces.

struct XMLTag
    name::String
    attrs::Dict{String,String}
    closing::Bool      # </name>
    selfclosing::Bool  # <name/>
end

const _XML_ATTR = r"([A-Za-z_:][-\w:.]*)\s*=\s*(?:\"([^\"]*)\"|'([^']*)')"

_xml_unescape(s::AbstractString) =
    replace(s, "&lt;" => "<", "&gt;" => ">", "&quot;" => "\"", "&apos;" => "'", "&amp;" => "&")

function _parse_tag(body::AbstractString)
    closing = startswith(body, "/")
    selfclosing = endswith(body, "/")
    inner = strip(chop(body; head = closing ? 1 : 0, tail = selfclosing ? 1 : 0))
    m = match(r"^[^\s/>]+", inner)
    name = m === nothing ? "" : String(m.match)
    attrs = Dict{String,String}()
    for a in eachmatch(_XML_ATTR, inner)
        attrs[a.captures[1]] = _xml_unescape(something(a.captures[2], a.captures[3]))
    end
    return XMLTag(name, attrs, closing, selfclosing)
end

"""
    foreach_xml(f, io_or_path)

Call `f(tag::XMLTag, text::String)` for every element tag in document order,
where `text` is the character data between the previous tag and this one
(stripped). Used by the MATSim importers.
"""
function foreach_xml(f, src::AbstractString)
    isfile(src) || throw(ArgumentError("no such file: $src"))
    return open(io -> foreach_xml(f, io), src)
end

function foreach_xml(f, io::IO)
    doc = read(io, String)
    i = firstindex(doc)
    n = lastindex(doc)
    while i <= n
        lt = findnext('<', doc, i)
        lt === nothing && break
        text = strip(doc[i:prevind(doc, lt)])
        if startswith(SubString(doc, lt), "<!--")
            e = findnext("-->", doc, lt)
            e === nothing && throw(ArgumentError("unterminated XML comment"))
            i = last(e) + 1
            continue
        end
        gt = findnext('>', doc, lt)
        gt === nothing && throw(ArgumentError("unterminated XML tag"))
        body = doc[nextind(doc, lt):prevind(doc, gt)]
        i = gt + 1
        (startswith(body, "?") || startswith(body, "!")) && continue
        f(_parse_tag(body), _xml_unescape(text))
    end
    return nothing
end

"""
    parse_matsim_time(s) -> Float64

Parse a MATSim time string (`"HH:MM:SS"`, `"HH:MM"`, or plain seconds) into
seconds since midnight. Hours may exceed 24. Empty or `"undefined"` gives `NaN`.
"""
function parse_matsim_time(s::AbstractString)
    s = strip(s)
    (isempty(s) || s == "undefined") && return NaN
    parts = split(s, ':')
    length(parts) == 1 && return parse(Float64, parts[1])
    h = parse(Float64, parts[1])
    m = parse(Float64, parts[2])
    sec = length(parts) >= 3 ? parse(Float64, parts[3]) : 0.0
    return 3600h + 60m + sec
end

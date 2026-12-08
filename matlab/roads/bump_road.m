function road = bump_road(p)
%BUMP_ROAD Compatibility wrapper for the shared raised-cosine road.

if nargin < 1 || isempty(p)
    p = params();
end
road = make_bump(p);
end

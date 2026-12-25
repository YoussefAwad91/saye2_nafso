function angle = wrapYaw(angle)
%WRAPYAW Principal signed heading difference in radians.
angle = atan2(sin(angle), cos(angle));
end

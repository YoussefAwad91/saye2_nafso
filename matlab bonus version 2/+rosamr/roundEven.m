function rounded=roundEven(value)
% Python round(x) at half-integers, including negative values.
base=floor(value);
fraction=value-base;
rounded=base+(fraction>.5 | (fraction==.5 & mod(base,2)~=0));
end

classdef PythonRandom < handle
    % CPython integer-seeded MT19937, random(), gauss(), and _randbelow().
    properties (Access=private)
        mt
        index = 625
        spare = NaN
    end
    methods
        function obj=PythonRandom(seed)
            persistent initial mask
            if isempty(initial)
                mask=uint64(4294967295);
                initial=zeros(1,624,'uint32'); initial(1)=uint32(19650218);
                for i=2:624
                    x=initial(i-1);
                    initial(i)=uint32(bitand(uint64(bitxor(x,bitshift(x,-30)))*1812433253+uint64(i-1),mask));
                end
            end
            key=uint64(abs(seed));
            if key>mask, key=[bitand(key,mask),bitshift(key,-32)]; end
            mt=initial; i=2; j=1;
            for k=1:max(624,numel(key))
                x=mt(i-1);
                a=uint32(bitand(uint64(bitxor(x,bitshift(x,-30)))*1664525,mask));
                mt(i)=uint32(bitand(uint64(bitxor(mt(i),a))+key(j)+uint64(j-1),mask));
                i=i+1; j=j+1;
                if i>624, mt(1)=mt(624); i=2; end
                if j>numel(key), j=1; end
            end
            for k=1:623
                x=mt(i-1);
                a=uint32(bitand(uint64(bitxor(x,bitshift(x,-30)))*1566083941,mask));
                mt(i)=uint32(bitand(uint64(bitxor(mt(i),a))+uint64(4294967296-i+1),mask));
                i=i+1;
                if i>624, mt(1)=mt(624); i=2; end
            end
            mt(1)=uint32(2147483648);
            obj.mt=mt;
        end
        function value=random(obj)
            a=double(bitshift(obj.word(),-5)); b=double(bitshift(obj.word(),-6));
            value=(a*67108864+b)/9007199254740992;
        end
        function value=gauss(obj,mu,sigma)
            if isnan(obj.spare)
                phase=2*pi*obj.random();
                radius=sqrt(-2*log(1-obj.random()));
                z=cos(phase)*radius;
                obj.spare=sin(phase)*radius;
            else
                z=obj.spare; obj.spare=NaN;
            end
            value=mu+z*sigma;
        end
        function value=uniform(obj,a,b)
            value=a+(b-a)*obj.random();
        end
        function value=below(obj,n)
            k=floor(log2(n))+1;
            value=double(bitshift(obj.word(),k-32));
            while value>=n
                value=double(bitshift(obj.word(),k-32));
            end
        end
    end
    methods (Access=private)
        function value=word(obj)
            if obj.index>624
                m=obj.mt;
                for k={1:227,228:454,455:623,624}
                    ix=k{1};
                    after=mod(ix,624)+1;
                    lower=bitand(m(after),uint32(2147483647));
                    y=bitor(bitand(m(ix),uint32(2147483648)),lower);
                    tap=m(mod(ix+396,624)+1);
                    mixed=bitxor(tap,bitshift(y,-1));
                    odd=bitand(y,1)~=0;
                    mixed(odd)=bitxor(mixed(odd),uint32(2567483615));
                    m(ix)=mixed;
                end
                obj.mt=m; obj.index=1;
            end
            value=obj.mt(obj.index); obj.index=obj.index+1;
            value=bitxor(value,bitshift(value,-11));
            value=bitxor(value,bitand(bitshift(value,7),uint32(2636928640)));
            value=bitxor(value,bitand(bitshift(value,15),uint32(4022730752)));
            value=bitxor(value,bitshift(value,-18));
        end
    end
end

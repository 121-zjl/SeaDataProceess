function [Feature,Spot_Out_Struct] =  Feature_Extraction_new(Spot_Out_Struct,doppler_spectrum,threshold)
if(Spot_Out_Struct.SpotNum>0)
    for SpotCnt=1:Spot_Out_Struct.SpotNum
        [Y,I] = max(doppler_spectrum(SpotCnt,:)); 
        if(I(1)<=200)
           Target_Region=abs(doppler_spectrum(SpotCnt,1:400));
        elseif(I(1)<(length(doppler_spectrum(1,:))-200))
           Target_Region=abs(doppler_spectrum(SpotCnt,I(1)-200:I(1)+200));
        else
           Target_Region=abs(doppler_spectrum(SpotCnt,end-400:end));
        end

        %计算过门限线段个数
        Over_threshold=(Target_Region).^2>mean(threshold)/4;
        [L,extreme_point_num]=bwlabel(Over_threshold);

         %这里需要一个逻辑，剔除孤立的过门限点
        target_pos=L;%目标坐标初始化
        real_extreme_point_num=0;
        extrem_point_num=0;%极大值点个数
        extrem_point_value=0;%极大值点值
        Target_Region=smooth(Target_Region,3).';
        for label_num=1:1:extreme_point_num
            label_pos=find(L==label_num);
            if(length(label_pos)>1)
                real_extreme_point_num=real_extreme_point_num+1;
                target_pos(label_pos)=1;
                label_len(real_extreme_point_num)=length(label_pos);
                %计算极大值点个数,以及每个极大值点的值
                if(label_len(real_extreme_point_num)==2)%只有两个点是，最大值为极值点
                    extrem_point_num=extrem_point_num+1;
                    extrem_point_value(extrem_point_num)=max(abs(Target_Region(label_pos)));
                else%3个点以上时，要寻找极值点的数量和位置
                    if(Target_Region(label_pos(1))>Target_Region(label_pos(2)))
                        extrem_point_num=extrem_point_num+1;
                        extrem_point_value(extrem_point_num)=Target_Region(label_pos(1));
                    end
                    if((Target_Region(label_pos(label_len(real_extreme_point_num)))>Target_Region(label_pos(label_len(real_extreme_point_num)-1))))
                        extrem_point_num=extrem_point_num+1;
                        extrem_point_value(extrem_point_num)=Target_Region(label_pos(label_len(real_extreme_point_num)));
                    end
                    for in_label_cnt=2: label_len(real_extreme_point_num)-1
                         if((Target_Region(label_pos(in_label_cnt))>Target_Region(label_pos(in_label_cnt-1)))&&(Target_Region(label_pos(in_label_cnt))>Target_Region(label_pos(in_label_cnt+1))))
                            extrem_point_num=extrem_point_num+1;
                            extrem_point_value(extrem_point_num)=Target_Region(label_pos(in_label_cnt));
                         end
                    end            
                end            

            else
                target_pos(label_pos)=0;
            end
        end

    %     if(real_extreme_point_num==0)
    %         Spot_Out_Struct.SpotNum=Spot_Out_Struct.SpotNum-1;
    %         for n=SpotCnt:Spot_Out_Struct.SpotNum
    %             Spot_Out_Struct.range(n)=Spot_Out_Struct.range(n+1);
    %             Spot_Out_Struct.velocity(n)=Spot_Out_Struct.velocity(n+1);  
    %             Spot_Out_Struct.angle(n)=Spot_Out_Struct.angle(n+1);  
    %             Spot_Out_Struct.amp(n)=Spot_Out_Struct.amp(n+1);  
    %             Spot_Out_Struct.Beam_index(n)=Spot_Out_Struct.Beam_index(n+1);  
    %         end
    %         SpotCnt=SpotCnt-1;
    %         continue;
    %     end

        if(real_extreme_point_num==0)

            Spot_Out_Struct.range(SpotCnt)=0;
            Spot_Out_Struct.velocity(SpotCnt)=0;  
            Spot_Out_Struct.angle(SpotCnt)=0;  
            Spot_Out_Struct.amp(SpotCnt)=0;  
            Spot_Out_Struct.Beam_index(SpotCnt)=0;  
            Feature(SpotCnt).Label_Num=0;%过门限线段个数
            Feature(SpotCnt).Extrem_Num=0;%极大值点个数
            Feature(SpotCnt).Extrem_Value=0;%极大值点值
            Feature(SpotCnt).Extrem_Ratio=0;
            Feature(SpotCnt).Target_Point_Num=0;
            Feature(SpotCnt).var=0;
            continue;
        end

        Feature(SpotCnt).Label_Num=real_extreme_point_num;%过门限线段个数
        Feature(SpotCnt).Extrem_Num=extrem_point_num;%极大值点个数
        Feature(SpotCnt).Extrem_Value=extrem_point_value;%极大值点值
        if(extrem_point_num==1)        
            mean_noise=mean(Target_Region.*(1-target_pos));
            max_noise=max(Target_Region.*(1-target_pos));
            Feature(SpotCnt).Extrem_Ratio=extrem_point_value/max_noise(1);
        elseif(extrem_point_num>1)
            extrem_point_value_ascend=sort(extrem_point_value,2,'ascend');
            Feature(SpotCnt).Extrem_Ratio=extrem_point_value_ascend(end)/extrem_point_value_ascend(end-1);
        end    
        Target_valid=Target_Region.*target_pos;%取出目标点
        Feature(SpotCnt).Target_Point_Num=sum(Over_threshold);%过门限的点的个数，门限的值有待确认是否合适

        f_n=abs(Target_valid)/sum(abs(Target_valid));
        n_1=sum((1:length(Target_valid)).*f_n);
        y_var=sum(((1:length(Target_valid))-n_1).^2.*f_n);  
        Feature(SpotCnt).var=y_var;
    end
else
%             Spot_Out_Struct.range=0;
%             Spot_Out_Struct.velocity=0;  
%             Spot_Out_Struct.angle=0;  
%             Spot_Out_Struct.amp=0;  
%             Spot_Out_Struct.Beam_index=0;  
            Feature(1).Label_Num=0;%过门限线段个数
            Feature(1).Extrem_Num=0;%极大值点个数
            Feature(1).Extrem_Value=0;%极大值点值
            Feature(1).Extrem_Ratio=0;
            Feature(1).Target_Point_Num=0;
            Feature(1).var=0;
end
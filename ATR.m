function [Spot_Out_Struct] =  ATR(Spot_Out_Struct,Feature,Para)
SNR_thres=45;   %单位dB，大于这个门限的目标认为会产生多径假目标
SNR_diff_thres=25; %单位dB，信噪比低于目标信噪比这个门限以上的认为是假目标
% SNR_diff_thres=10; %单位dB，信噪比低于目标信噪比这个门限以上的认为是假目标

Range_thres=5;  %单位km，与目标之间距离大于这个门限的目标认为不是由目标的多径引起的
Angle_thres=2;  %单位°，与目标之间角度偏差大于这个门限的目标认为不是由该目标的多径引起的
% Angle_thres=4;  %单位°，与目标之间角度偏差大于这个门限的目标认为不是由该目标的多径引起的
Velocity_thres=4;%单位m/s，与目标之间速度偏差大于这个门限的目标认为不是由该目标的多径引起的
Velocity_thres=10;%单位m/s，与目标之间速度偏差大于这个门限的目标认为不是由该目标的多径引起的
Velocity_thres=8;%单位m/s，与目标之间速度偏差大于这个门限的目标认为不是由该目标的多径引起的

 if(Spot_Out_Struct.SpotNum>0)
     
    Spot_Out_Struct.isUnknown(1:Spot_Out_Struct.SpotNum)=0;
    Spot_Out_Struct.isBird(1:Spot_Out_Struct.SpotNum)=0;
    Spot_Out_Struct.isDrone(1:Spot_Out_Struct.SpotNum)=0;
    Spot_Out_Struct.isPlane(1:Spot_Out_Struct.SpotNum)=0;
    Spot_Out_Struct.isFalse(1:Spot_Out_Struct.SpotNum)=0;
    for SpotCnt=1:Spot_Out_Struct.SpotNum
        if(Spot_Out_Struct.amp(SpotCnt)>SNR_thres)
            if(Spot_Out_Struct.isFalse(SpotCnt)==0)
                for cnt_after=SpotCnt+1:Spot_Out_Struct.SpotNum
                    if(Spot_Out_Struct.isFalse(cnt_after)==0)
                        if(((Spot_Out_Struct.amp(SpotCnt)-Spot_Out_Struct.amp(cnt_after))>SNR_diff_thres)&&(abs(Spot_Out_Struct.velocity(SpotCnt)-Spot_Out_Struct.velocity(cnt_after))<Velocity_thres)&&(abs(Spot_Out_Struct.range(SpotCnt)-Spot_Out_Struct.range(cnt_after))<Range_thres)&&(abs(Spot_Out_Struct.angle(SpotCnt)-Spot_Out_Struct.angle(cnt_after))<Angle_thres))
                            Spot_Out_Struct.isFalse(cnt_after)=1;
                        end
                    end
                end
            end
        else
            return;
        end
        
    end
 else 
    Spot_Out_Struct.isUnknown=0;
    Spot_Out_Struct.isBird=0;
    Spot_Out_Struct.isDrone=0;
    Spot_Out_Struct.isPlane=0;
 end

% % %  if(Spot_Out_Struct.SpotNum>0)
% % %     for SpotCnt=1:Spot_Out_Struct.SpotNum
% % %         Spot_Out_Struct.isUnknown(SpotCnt)=0;
% % %         Spot_Out_Struct.isBird(SpotCnt)=0;
% % %         Spot_Out_Struct.isDrone(SpotCnt)=0;
% % %         Spot_Out_Struct.isPlane(SpotCnt)=0;
% % %         Spot_Out_Struct.isFalse(SpotCnt)=0;
% % %         if( (Spot_Out_Struct.range(SpotCnt)<5)&&(((Spot_Out_Struct.angle(SpotCnt)<=-55)&&(Spot_Out_Struct.angle(SpotCnt)>-60)&&(Spot_Out_Struct.range(SpotCnt)>2.4))...
% % %                 ||((Spot_Out_Struct.angle(SpotCnt)<=-50)&&(Spot_Out_Struct.angle(SpotCnt)>-55)&&(Spot_Out_Struct.range(SpotCnt)>2.1))...
% % %                 ||((Spot_Out_Struct.angle(SpotCnt)<=-45)&&(Spot_Out_Struct.angle(SpotCnt)>-50)&&(Spot_Out_Struct.range(SpotCnt)>2.0))...
% % %                 ||((Spot_Out_Struct.angle(SpotCnt)<=-40)&&(Spot_Out_Struct.angle(SpotCnt)>-45)&&(Spot_Out_Struct.range(SpotCnt)>1.8))...
% % %                 ||((Spot_Out_Struct.angle(SpotCnt)<=-30)&&(Spot_Out_Struct.angle(SpotCnt)>-40)&&(Spot_Out_Struct.range(SpotCnt)>1.6))...
% % %                 ||((Spot_Out_Struct.angle(SpotCnt)<=-20)&&(Spot_Out_Struct.angle(SpotCnt)>-30)&&(Spot_Out_Struct.range(SpotCnt)>1.5))))
% % %             Spot_Out_Struct.isFalse(SpotCnt)=1;
% % %         elseif(abs(Spot_Out_Struct.velocity(SpotCnt))<=5)%低速目标，将来具体判断值改为可设置
% % %             Spot_Out_Struct.isUnknown(SpotCnt)=1;
% % %         elseif((abs(Spot_Out_Struct.velocity(SpotCnt))>3)&&(abs(Spot_Out_Struct.velocity(SpotCnt))<=100))
% % %     %         if(Feature(SpotCnt).Extrem_Num<=Para.Extreme_Num)
% % %     %            if(( Feature(SpotCnt).Feature_1>Para.Extreme_Ratio)&&(Feature(SpotCnt).Feature_3<Para.Equivalent_Var)&&(Feature(SpotCnt).Feature_4<Para.Doppler_Length))
% % %     %            Spot_Out_Struct.isDrone(SpotCnt)=1;
% % %     %            else
% % %     %                Spot_Out_Struct.isBird(SpotCnt)=1;
% % %     %            end
% % %     %         else
% % %     %            Spot_Out_Struct.isBird(SpotCnt)=1;
% % %     %         end
% % %             if(Feature(SpotCnt).Extrem_Num==1)
% % %                 Spot_Out_Struct.isDrone(SpotCnt)=1;
% % %             else
% % %                  Spot_Out_Struct.isBird(SpotCnt)=1;
% % %             end
% % %         elseif(abs(Spot_Out_Struct.velocity(SpotCnt))>100)
% % %             Spot_Out_Struct.isPlane(SpotCnt)=1;
% % %         end
% % %     end
% % %  else 
% % %     Spot_Out_Struct.isUnknown=0;
% % %     Spot_Out_Struct.isBird=0;
% % %     Spot_Out_Struct.isDrone=0;
% % %     Spot_Out_Struct.isPlane=0;
% % %  end
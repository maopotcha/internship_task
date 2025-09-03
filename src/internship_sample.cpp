#include <ros/ros.h>
#include <std_msgs/String.h>
#include <std_msgs/Float64.h>
#include <sensor_msgs/JointState.h>

#include <sstream>

const static int NUM_AXIS = 4;                               //ショベルの動く軸(swing, boom, arm, bucket)の数
const static int SWING = 0, BOOM = 1, ARM = 2, BUCKET = 3;   //各軸のIDの定義
const static int MODE0 = 0, MODE1 = 1, MODE2 = 2, MODE3 = 3, MODE4 = 4, MODE5 = 5, MODE6 = 6, MODE7 = 7, MODE8 = 8;
const static double SRES_ERROR = 0.1;

std::vector<double> joint_pos(NUM_AXIS); //各関節の現在角度

/* subscribe対象のメッセージを受信する度に一度実行される関数 */
void jointStateCallback(const sensor_msgs::JointState::ConstPtr &msg)
{
    //ここにはjoint_stateメッセージを受信した時に行う処理を記述する
    for (int i = 0; i < msg->name.size(); i++)
    {
        if (msg->name[i] == "swing_joint")
        {
            joint_pos[SWING] = msg->position[i];
        }
        else if (msg->name[i] == "boom_joint")
        {
            joint_pos[BOOM] = msg->position[i];
        }
        else if (msg->name[i] == "arm_joint")
        {
            joint_pos[ARM] = msg->position[i];
        }
        else if (msg->name[i] == "bucket_joint")
        {
            joint_pos[BUCKET] = msg->position[i];
        }
    }
}

int main(int argc, char **argv)
{
    std::vector<std_msgs::Float64> joint_cmd(NUM_AXIS); //各関節の目標角度
    std::vector<double> joint_error(NUM_AXIS); //各関節の目標角度と現在角度の差分
    double error_norm = 0.1;

    ros::init(argc, argv, "sample_node");
    ros::NodeHandle n;

    /* Publisherの宣言 */
    ros::Publisher swing_cmd_pub = n.advertise<std_msgs::Float64>("zx120/swing/cmd", 100);
    ros::Publisher boom_cmd_pub = n.advertise<std_msgs::Float64>("zx120/boom/cmd", 100);
    ros::Publisher arm_cmd_pub = n.advertise<std_msgs::Float64>("zx120/arm/cmd", 100);
    ros::Publisher bucket_cmd_pub = n.advertise<std_msgs::Float64>("zx120/bucket/cmd", 100);

    /* Subscriberの宣言 */
    ros::Subscriber joint_state_sub = n.subscribe("zx120/joint_states", 100, jointStateCallback);

    /* While loopが回る周期 [Hz] */
    ros::Rate loop_rate(10);

    double theta_ref[NUM_AXIS];
    int count = 0;
    int mode = MODE0; //最初の状態機械をMODE0とする

    joint_cmd[SWING].data =0.0;
    joint_cmd[BOOM].data =-0.4;
    joint_cmd[ARM].data =1.0;
    joint_cmd[BUCKET].data =0.0;

    while (ros::ok())
    {
        // ROS_INFO("msg=%f", joint_pos_cmd[SWING].data);

        /* 各関節誤差のnorm値を計算する */
        for (int i = 0; i < NUM_AXIS; i++)
        {
//            joint_error[i] = joint_cmd[i].data - joint_pos[i];
            joint_error[i] = theta_ref[i] - joint_pos[i];
            error_norm += pow(joint_error[i], 2.0);
        }
        error_norm = sqrt(error_norm);

        switch (mode)
        {
        case MODE0:
            // joint_cmd[SWING].data =0.0;
            // joint_cmd[BOOM].data =-0.4;
            // joint_cmd[ARM].data =1.0;
            //joint_cmd[BUCKET].data =0.0;
            
            theta_ref[SWING]=0.0;
            theta_ref[BOOM]=-0.4;
            theta_ref[ARM]=1.0;
            theta_ref[BUCKET]=0.0;


            joint_cmd[SWING].data =joint_pos[SWING]+0.05*3.0;
            //joint_cmd[BOOM].data =joint_pos[BOOM]+0.05*1.0;
            //joint_cmd[ARM].data =joint_pos[ARM]+0.05*1.0;
            //joint_cmd[BUCKET].data =joint_pos[BUCKET]+0.05*1.0;

             if (joint_cmd[SWING].data>theta_ref[SWING])
            {
                joint_cmd[SWING].data=theta_ref[SWING];
            }
            
           /*if (joint_cmd[BOOM].data<theta_ref[BOOM])
            {
                joint_cmd[BOOM].data=theta_ref[BOOM];
            }*/

           /* if (joint_cmd[ARM].data>theta_ref[ARM])
            {
                joint_cmd[ARM].data=theta_ref[ARM];
            }

            if (joint_cmd[BUCKET].data>theta_ref[BUCKET])
            {
                joint_cmd[BUCKET].data=theta_ref[BUCKET];
            }*/

            /* 状態機械の遷移条件と遷移先の状態機械を記述する */
            if (error_norm < SRES_ERROR)
            {
                //mode = MODE1;
                ROS_INFO("error_norm < SRES_ERROR!");
                count+=1;
                if(count>10){
                    mode=MODE1;
                    count=0;
                }
            }
            else{
                count=0;
            }
            break;

        case MODE1:
            //joint_cmd[SWING].data =0.0;
            //joint_cmd[BOOM].data =-0.4;
            //joint_cmd[ARM].data =1.0;
            //joint_cmd[BUCKET].data =0.0;

            theta_ref[SWING]=0.0;
            theta_ref[BOOM]=-0.4;
            theta_ref[ARM]=1.0;
            theta_ref[BUCKET]=0.0;

            //joint_cmd[SWING].data =joint_pos[SWING]-0.05*1.0;
            joint_cmd[BOOM].data =joint_pos[BOOM]+0.05*0.8;
            //joint_cmd[ARM].data =joint_pos[ARM]-0.05*1.5;
            //joint_cmd[BUCKET].data =joint_pos[BUCKET]-0.05*1.5;

           //if (joint_cmd[SWING].data>theta_ref[SWING])
            //{
             //   joint_cmd[SWING].data=theta_ref[SWING];
            //}
            
            if (joint_cmd[BOOM].data>theta_ref[BOOM])
            {
                joint_cmd[BOOM].data=theta_ref[BOOM];
            }

            //if (joint_cmd[ARM].data<theta_ref[ARM])
            //{
           //     joint_cmd[ARM].data=theta_ref[ARM];
           // }

            //if (joint_cmd[BUCKET].data<theta_ref[BUCKET])
            //{
            //    joint_cmd[BUCKET].data=theta_ref[BUCKET];
            //}


            /* 状態機械の遷移条件と遷移先の状態機械を記述する */
            if (error_norm < SRES_ERROR)
            {
                //mode = MODE2; 
                ROS_INFO("error_norm < SRES_ERROR!");
                count+=1;
                if(count>10){
                    mode=MODE2;
                    count=0;
                }
            }
            else{
                count=0;
            }
            break;

       case MODE2:
               joint_cmd[SWING].data =0.0;
               joint_cmd[BOOM].data =-0.4;
               joint_cmd[ARM].data =1.3;
               joint_cmd[BUCKET].data =0.0;

               theta_ref[SWING]=0.0;
               theta_ref[BOOM]=-0.4;
               theta_ref[ARM]=1.3;
               theta_ref[BUCKET]=0.0;


        //     joint_cmd[SWING].data =joint_pos[SWING]+0.05*1.0;
               //joint_cmd[BOOM].data =joint_pos[BOOM]-0.05*1.5;
              //joint_cmd[ARM].data =joint_pos[ARM]+0.05*3.0;
              joint_cmd[ARM].data +=0.05*1.0;
               //joint_cmd[BUCKET].data =joint_pos[BUCKET]+0.05*1.5;
        
        //     if (joint_cmd[SWING].data>theta_ref[SWING])
        //     {
        //         joint_cmd[SWING].data=theta_ref[SWING];
        //     }
            
              // if (joint_cmd[BOOM].data<theta_ref[BOOM])
              // {
              //     joint_cmd[BOOM].data=theta_ref[BOOM];
              // }

               if (joint_cmd[ARM].data>theta_ref[ARM])
               {
                   joint_cmd[ARM].data=theta_ref[ARM];
               }

              // if (joint_cmd[BUCKET].data>theta_ref[BUCKET])
              // {
              //     joint_cmd[BUCKET].data=theta_ref[BUCKET];
              // }

               /* 状態機械の遷移条件と遷移先の状態機械を記述する */
               if (error_norm < SRES_ERROR)
               {
                  // mode = MODE3; 
                   ROS_INFO("error_norm < SRES_ERROR!");
                   count+=1;
                   if(count>10){
                       mode=MODE3;
                       count=0;
                   }
               }
              else{
                   count=0;
               }
              break;

        case MODE3:
             //joint_cmd[SWING].data =0.0;
            //  joint_cmd[BOOM].data =-0.4;
            //  joint_cmd[ARM].data =1.6;
            //  joint_cmd[BUCKET].data =1.4;
 
             theta_ref[SWING]=0.0;
             theta_ref[BOOM]=-0.4;
             theta_ref[ARM]=1.6;
             theta_ref[BUCKET]=1.4;


            //   joint_cmd[SWING].data =joint_pos[SWING]+0.05*1.0;
             //  joint_cmd[BOOM].data =joint_pos[BOOM]-0.05*1.0;
            //    joint_cmd[ARM].data =joint_pos[ARM]+0.05*3.0;
                joint_cmd[ARM].data +=0.05*1.0;
               //joint_cmd[BUCKET].data =joint_pos[BUCKET]+0.05*3.0;
                joint_cmd[BUCKET].data +=0.05*1.5;

              /* if (joint_cmd[SWING].data>theta_ref[SWING])
               {
                 joint_cmd[SWING].data=theta_ref[SWING];
               }*/
             
              // if (joint_cmd[BOOM].data<theta_ref[BOOM])
              // {
               //    joint_cmd[BOOM].data=theta_ref[BOOM];
               //}

               if (joint_cmd[ARM].data>theta_ref[ARM])
               {
                   joint_cmd[ARM].data=theta_ref[ARM];
               }   

               if (joint_cmd[BUCKET].data>theta_ref[BUCKET])
               {
                   joint_cmd[BUCKET].data=theta_ref[BUCKET];
               }

               /* 状態機械の遷移条件と遷移先の状態機械を記述する */
               if (error_norm < SRES_ERROR)
               {
                // mode = MODE4; 
                   ROS_INFO("error_norm < SRES_ERROR!");
                   count+=1;
                   if(count>10){
                       mode=MODE4;
                       count=0;
                   }
               }
               else{
                   count=0;
               }
               break;

        case MODE4:
            //    joint_cmd[SWING].data =0.0;
            //    joint_cmd[BOOM].data =-0.6;
            //    joint_cmd[ARM].data =1.8;
            //    joint_cmd[BUCKET].data =2.0;

               theta_ref[SWING]=0.0;
               theta_ref[BOOM]=-0.6;
               theta_ref[ARM]=1.8;
               theta_ref[BUCKET]=2.0;


            // joint_cmd[SWING].data =joint_pos[SWING]+0.05*1.0;
               joint_cmd[BOOM].data =joint_pos[BOOM]-0.05*1.0;
            //    joint_cmd[ARM].data =joint_pos[ARM]+0.05*2.5;
               joint_cmd[ARM].data +=0.05*1.0;
            //    joint_cmd[BUCKET].data =joint_pos[BUCKET]+0.05*2.5;
               joint_cmd[BUCKET].data +=0.05*1.5;

        //     if (joint_cmd[SWING].data>theta_ref[SWING])
        //     {
        //         joint_cmd[SWING].data=theta_ref[SWING];
        //     }
            
                 if (joint_cmd[BOOM].data<theta_ref[BOOM])
               {
                 joint_cmd[BOOM].data=theta_ref[BOOM];
               }

               if (joint_cmd[ARM].data>theta_ref[ARM])
               {
                   joint_cmd[ARM].data=theta_ref[ARM];
               }

               if (joint_cmd[BUCKET].data>theta_ref[BUCKET])
               {
                   joint_cmd[BUCKET].data=theta_ref[BUCKET];
               }
            

  
        //     /* 状態機械の遷移条件と遷移先の状態機械を記述する */
             if (error_norm < SRES_ERROR)
             {
        //         mode = MODE5; 
                //    ROS_INFO("error_norm < SRES_ERROR!");
                   count+=1;
                   if(count>10){
                       mode=MODE5;
                       count=0;
                   }
             }
             else{
                 count=0;
             }
             break;

        case MODE5:
             

               theta_ref[SWING]=-1.7;
               theta_ref[BOOM]=-0.6;
               theta_ref[ARM]=1.8;
               theta_ref[BUCKET]=2.0;


               joint_cmd[SWING].data =joint_pos[SWING]-0.05*4.5;
        //     joint_cmd[BOOM].data =joint_pos[BOOM]+0.05*1.0;
        //     joint_cmd[ARM].data =joint_pos[ARM]+0.05*1.0;
        //     joint_cmd[BUCKET].data =joint_pos[BUCKET]+0.05*1.0;

               if (joint_cmd[SWING].data<theta_ref[SWING])
               {
                   joint_cmd[SWING].data=theta_ref[SWING];
               }
            
        //     if (joint_cmd[BOOM].data>theta_ref[BOOM])
        //     {
        //         joint_cmd[BOOM].data=theta_ref[BOOM];
        //     }

        //     if (joint_cmd[ARM].data>theta_ref[ARM])
        //     {
        //         joint_cmd[ARM].data=theta_ref[ARM];
        //     }

        //     if (joint_cmd[BUCKET].data>theta_ref[BUCKET])
        //     {
        //         joint_cmd[BUCKET].data=theta_ref[BUCKET];
        //     }

            
             /* 状態機械の遷移条件と遷移先の状態機械を記述する */
             if (error_norm < SRES_ERROR)
               {
                //   mode = MODE6  ;
                //    ROS_INFO("error_norm < SRES_ERROR!");
                   count+=1;
                   if(count>10){
                       mode=MODE6;
                       count=0;
                   }
               }
               else{
                   count=0;
               }
               break;

        case MODE6:
            //  joint_cmd[SWING].data =-1.7;
            //  joint_cmd[BOOM].data =-0.6;
            //  joint_cmd[ARM].data =1.4;
            //  joint_cmd[BUCKET].data =0.7;

             theta_ref[SWING]=-1.7;
             theta_ref[BOOM]=-0.6;
             theta_ref[ARM]=1.4;
             theta_ref[BUCKET]=0.7;

        //     joint_cmd[SWING].data =joint_pos[SWING]+0.05*1.0;
            // joint_cmd[BOOM].data =joint_pos[BOOM]-0.05*1.0;
            //  joint_cmd[ARM].data =joint_pos[ARM]-0.05*2.5;
            joint_cmd[ARM].data -=0.05*1.0;
            // joint_cmd[BUCKET].data =joint_pos[BUCKET]-0.05*2.5;
             joint_cmd[BUCKET].data -=0.05*1.5;

        //     if (joint_cmd[SWING].data>theta_ref[SWING])
        //     {
        //         joint_cmd[SWING].data=theta_ref[SWING];
        //     }
            
         //    if (joint_cmd[BOOM].data<theta_ref[BOOM])
           //  {
             //    joint_cmd[BOOM].data=theta_ref[BOOM];
           //  }

             if (joint_cmd[ARM].data<theta_ref[ARM])
             {
                 joint_cmd[ARM].data=theta_ref[ARM];
             }

             if (joint_cmd[BUCKET].data<theta_ref[BUCKET])
             {
                 joint_cmd[BUCKET].data=theta_ref[BUCKET];
             }

        //     /* 状態機械の遷移条件と遷移先の状態機械を記述する */
             if (error_norm < SRES_ERROR)
             {
        //         mode = MODE7;
                   ROS_INFO("error_norm < SRES_ERROR!");
                   count+=1;
                   if(count>10){
                       mode=MODE7;
                       count=0;
                   }
               }
             else{
                 count=0;
             }
             break;

        case MODE7:
            //    joint_cmd[SWING].data =-1.7;
            //    joint_cmd[BOOM].data =-0.7;
            //    joint_cmd[ARM].data =1.1;
            //    joint_cmd[BUCKET].data =0.0;

               theta_ref[SWING]=-1.7;
               theta_ref[BOOM]=-0.7;
               theta_ref[ARM]=1.1;
               theta_ref[BUCKET]=0.0;


        //     joint_cmd[SWING].data =joint_pos[SWING]+0.05*1.0;
               joint_cmd[BOOM].data =joint_pos[BOOM]-0.05*1.0;
        //       joint_cmd[ARM].data =joint_pos[ARM]-0.05*2.0;
               joint_cmd[ARM].data -=0.05*1.0;
               joint_cmd[BUCKET].data -=0.05*1.5;

        //     if (joint_cmd[SWING].data>theta_ref[SWING])
        //     {
        //         joint_cmd[SWING].data=theta_ref[SWING];
        //     }
              if (joint_cmd[BOOM].data<theta_ref[BOOM])
                {
                   joint_cmd[BOOM].data=theta_ref[BOOM];
               }

               if (joint_cmd[ARM].data<theta_ref[ARM])
               {
                    joint_cmd[ARM].data=theta_ref[ARM];
               }

               if (joint_cmd[BUCKET].data<theta_ref[BUCKET])
               {
                   joint_cmd[BUCKET].data=theta_ref[BUCKET];
               }

          //     /* 状態機械の遷移条件と遷移先の状態機械を記述する */
               if (error_norm < SRES_ERROR)
               {
                //   mode = MODE1;
                   count+=1;
                   if(count>10){
                    //    mode=MODE8;
                    //    count=0;
                    return 0;
                   }
               }
               else{
                   count=0;
               }
               break;

        // case MODE8:
        //     joint_cmd[SWING].data =-1.7;
        //     joint_cmd[BOOM].data =-0.6;
        //     joint_cmd[ARM].data =1.0;
        //     joint_cmd[BUCKET].data =0.0;

        //     theta_ref[SWING]=-1.7;
        //     theta_ref[BOOM]=-0.6;
        //     theta_ref[ARM]=1.0;
        //     theta_ref[BUCKET]=0.0;


        //    //  joint_cmd[SWING].data =joint_pos[SWING]+0.05*1.0;
        //     joint_cmd[BOOM].data =joint_pos[BOOM]+0.05*1.5;
        //     joint_cmd[ARM].data =joint_pos[ARM]-0.05*2.0;
        //    // joint_cmd[BUCKET].data =joint_pos[BUCKET]+0.05*1.5;

        //      /*if (joint_cmd[SWING].data>theta_ref[SWING])
        //     {
        //         joint_cmd[SWING].data=theta_ref[SWING];
        //     }*/
            
        //     if (joint_cmd[BOOM].data>theta_ref[BOOM])
        //     {
        //         joint_cmd[BOOM].data=theta_ref[BOOM];
        //     }

        //     if (joint_cmd[ARM].data<theta_ref[ARM])
        //     {
        //         joint_cmd[ARM].data=theta_ref[ARM];
        //     }

        //     //if (joint_cmd[BUCKET].data>theta_ref[BUCKET])
        //     //{
        //     //    joint_cmd[BUCKET].data=theta_ref[BUCKET];
        //     //}

        //     /* 状態機械の遷移条件と遷移先の状態機械を記述する */
        //    if (error_norm < SRES_ERROR)
        //     {
        //         //mode = MODE1;
        //         // ROS_INFO("error_norm < SRES_ERROR!");
        //         count+=1;
        //         if(count>10){
        //           //  mode=MODE0;
        //           //  count=0;
                  
        //         }
        //     }
        //     else{
        //         count=0;
        //     }

        //     break;

        default:
            ROS_WARN("mode has undefined value!");
            break;
        }

        /* 各関節の目標角度をROSメッセージとしてPublishする処理 */
        swing_cmd_pub.publish(joint_cmd[SWING]);
        boom_cmd_pub.publish(joint_cmd[BOOM]);
        arm_cmd_pub.publish(joint_cmd[ARM]);
        bucket_cmd_pub.publish(joint_cmd[BUCKET]);

        /* 表示させたい情報をROS_INFO関数でターミナル上へテキスト出力する */
        ROS_INFO("error_norm=%f, mode=%d, count=%d", error_norm, mode, count);
        ROS_INFO("joint_cmd[BUCKET]=%f", joint_cmd[BUCKET]);


        ros::spinOnce();
        loop_rate.sleep();
        error_norm = 0.0; /* error_normのクリア */
        //++count;
    }

    return 0; //プログラム終了
}
#pragma once

class Winglet {
   public:
    static void Start();
    static void Update();

   private:
    static bool IsWinglet();

    static bool is_winglet_;  // Set in Start(): Start() and Update() do nothing on other boards.
};

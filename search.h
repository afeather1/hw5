#pragma once

#include "mothership.h"
#include "seafloor_survey.h"

class Search
{
public:
    explicit Search(Mothership& mothership);
    SearchResult findShipwreck();

private:
    Mothership& mothership;
    SeafloorSurvey seafloorSurvey;
};

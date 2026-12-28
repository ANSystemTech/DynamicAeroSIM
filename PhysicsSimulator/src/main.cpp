#include "app/App.h"
#include <ostream>
#include <limits>

int main()
{
	App app{};

	app.run();

	std::cout << "\nPress enter to exit...";
	std::cin.ignore((std::numeric_limits<std::streamsize>::max)(), '\n');
	std::cin.get();

	return 0;
}
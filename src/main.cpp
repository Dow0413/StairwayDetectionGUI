#include <stairs/pclviewer.h>
#include <stairs/thread_config.h>
#include <QApplication>

int main (int argc, char *argv[])
{
  init_thread_config();

  QApplication a (argc, argv);
  PCLViewer w;
  w.show ();
  return a.exec ();
}

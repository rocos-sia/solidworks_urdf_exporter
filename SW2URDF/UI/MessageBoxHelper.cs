
using System.Windows;

namespace SW2URDF.UI
{
    public class MessageBoxHelper : IMessageBox
    {
        public MessageBoxResult Show(string message)
        {
            return MessageBox.Show(message);
        }

        public MessageBoxResult Show(string message, string caption, MessageBoxButton buttons)
        {
            if (buttons == MessageBoxButton.YesNo)
                return MessageBox.Show(message, caption, buttons, MessageBoxImage.Warning, MessageBoxResult.No);
            return MessageBox.Show(message, caption, buttons);
        }
    }
}
